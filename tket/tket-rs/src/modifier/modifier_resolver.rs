//! Resolve modifier chains by applying their combined modifiers to function bodies.
//!
//! The entry point of this module is [`resolve_modifier`], which takes a HUGR
//! and a pass scope. The resolver visits all nodes reachable from the scope's root.
//! To trace modifier chains, rebuild function bodies, and reconnect wires,
//! [`ModifierResolver`] keeps track of each rewrite using the following fields:
//! - `modifiers` stores control-array sizes, dagger parity, and exponent ports
//!   from the current chain. `controls` tracks the qubit wires between operations.
//! - `call_map` records static edges to reconnect calls and loaders to their
//!   definitions after inserting a rebuilt body.
//! - `modified_impls` caches definitions by original function and `ModifierCacheKey`.
//!   Reserving a definition before building its body lets recursive calls reuse it.
//!   `custom_adapters` caches wrappers that reorder control arguments.
//! - `new_callees` lists bodies to visit. `modified_functions` tracks original
//!   definitions for cleanup.
//!
//! ## Tracing a modifier chain
//!
//! Each modifier in a chain has a single consumer, either another modifier or
//! the final `CallIndirect` node.
//! ```text
//! LoadFunction -> Modifier* -> CallIndirect
//! ```
//! Any other structure is not supported at this point, such as:
//! ```text
//! LoadFunction -> Modifier -> CallIndirect
//!                 |
//!                 +-> Modifier -> CallIndirect.
//! ```
//! The resolver starts at a `CallIndirect` fed by a modifier chain and traces
//! backwards to its `LoadFunction`, accumulating the modifiers. It rebuilds
//! the loaded function in `apply_modification` or, for calls within a modified
//! body, in `modify_indirect_call`.
//! After resolution, original function nodes that have been replaced by solved
//! modified versions may be removed if they are no longer needed and the pass
//! scope allows removing them. Nodes whose interface must be preserved by the
//! scope are kept.
//!
//! ## Rebuilding a function body
//!
//! Each body gets its own `corresp_map`, which maps each original node and port
//! (`DirWire`) to zero or more replacement endpoints. After rewriting the inputs
//! and outputs, `modify_dfg_body` visits nodes from `worklist` in topological
//! order (reversed for dagger). Once `modify_op` has recorded the mappings for
//! all nodes, `connect_all` reconnects the mapped endpoints in the new body.
//!
//! ### Dagger and wire direction
//!
//! Applying dagger reverses both the order of operations and the direction of
//! wires carrying quantum data. Consider an `Rx` rotation followed by an `S` gate.
//! ```text
//! In(0) -------> [Rx] -------> [S] -------> Out(0)
//!                 ^
//!                 |
//!   angle(π) ----+
//! ```
//! The resulting graph after applying dagger should be:
//! ```text
//! In(0) -------> [Sdg] -------> [Rx] -------> Out(0)
//!                                ^
//!                                |
//! angle(π) ------- [fneg] ------+
//! ```
//! Looking at the edge between `Rx` and `S` in `h`,
//! one can see that the direction of the edge is reversed in the new graph.
//! In other words, the incoming port of `S` is mapped to the outgoing port of `Sdg`,
//! and the outgoing port of `Rx` is mapped to the incoming port of `Rx`.
//! On the other hand, when looking at the edge between `angle(π)` and `Rx`,
//! the outgoing port of `angle(π)` is not changed in the new graph,
//! but the incoming port of `Rx` is mapped to the incoming port of `fneg` that reverses the angle.
//! Therefore, the correspondence map should contain:
//! ```text
//! (S, In(0))          -> (Sdg, Out(0))
//! (Rx, Out(0))        -> (Rx, In(0))
//! (angle(π), Out(0))  -> (angle(π), Out(0))
//! (Rx, In(1))         -> (fneg, In(0))
//! ```
//! `wire_node_inout` uses `qubit_finder`, a [`TypeUnpacker`], to identify
//! ports whose types contain qubits. Under dagger those ports change direction,
//! while the angle still flows forward. The entry for `(Rx, In(1))` lets
//! `connect_all` route the angle to `fneg`. The gate rewrite connects the
//! new `fneg` output to `Rx` directly.
//!
//! ### Power resolution
//!
//!
//! Each power modifier adds an unsigned 64-bit exponent input to the replacement call.
//! Exponents on the same modifier chain are multiplied. For example,
//! `LoadFunction(f) -> Power(a) -> Power(b) -> CallIndirect` denotes
//! `a * b` applications of `f`.
//! A zero exponent returns the leading INOUT inputs unchanged.
//! For a positive count, a `TailLoop` runs the body that many times, feeding INOUT
//! outputs into the next iteration and reusing trailing input-only parameters.
//! When Power is combined with other modifiers, Control and Dagger modify the repeated body,
//! while nested modifier chains resolve their powers independently. Generated loops carry
//! `tket.power_loop` metadata so later rewrites preserve the forward counter and classical
//! loop-carried values.
//!
//! #### Exponent overflow in the current resolver
//!
//! The resolver currently combines exponents with HUGR's [64-bit `imul`], which
//! wraps modulo `2^64`. This may give incorrect results for nested powers with
//! very large exponents.
//!
//! ## Not supported:
//!
//! - Dagger of non-trivial CFGs: We cannot support dagger for complicated CFGs
//!   since it is not clear at all whether we should reverse the control flow or not.
//!   Currently, when any non-trivial cfg with more than one block is encountered during
//!   resolution in a daggered context, an error is returned.
//! - Branching in modifier chain: As noted above, we assume that a modifier is
//!   chained linearly.
//! - StateOrder edge with dagger: StateOrder edges are preserved for ordinary and controlled
//!   rewrites. Their reversal under dagger has not yet been implemented, thus we simply ignore them.
//! - User defined extension ops: There is no way to infer modified unknown extension ops
//!   that operate on quantum data. We currently raise an error if one is found.
// NICOLA: TODO: Mention custom implementations in the docs
use fxhash::FxHashSet;
use hugr::builder::BuildError;
use hugr_core::hugr::internal::HugrMutInternals;
use itertools::{Either, Itertools};
use std::{
    collections::{BTreeSet, HashMap, HashSet, VecDeque},
    iter, mem,
};

pub mod array_modify;
pub mod call_modify;
pub mod dfg_modify;
pub mod global_phase_modify;
pub mod tket_op_modify;

use super::{CombinedModifier, ModifierCacheKey};
use crate::passes::{InScope, PassScope, utils::unpack_container::TypeUnpacker};
use crate::{TketOp, extension::global_phase::GlobalPhase, modifier::Modifier};
use hugr::{
    HugrView, IncomingPort, Node, OutgoingPort, Port, PortIndex, Wire,
    builder::{CFGBuilder, Container, Dataflow, SubContainer},
    core::HugrNode,
    extension::{
        prelude::{MakeTuple, UnpackTuple, qb_t},
        simple_op::MakeExtensionOp,
    },
    hugr::{NodeMetadataMap, hugrmut::HugrMut},
    metadata::Metadata,
    ops::{CFG, OpTrait, OpType, handle::NodeHandle},
    std_extensions::{arithmetic::int_types::int_type, collections::array::array_type},
    types::{EdgeKind, FuncTypeBase, Signature, Type},
};

/// Metadata key marking tail loops generated during power modifier resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
struct IsPowerLoop;
impl Metadata for IsPowerLoop {
    const KEY: &'static str = "tket.power_loop";
    type Type<'hugr> = bool;
}

/// A wire endpoint identified by a node and a port, including its direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct DirWire<N = Node>(N, Port);

impl<N: HugrNode> std::fmt::Display for DirWire<N> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let dir = match self.1.as_directed() {
            Either::Left(_) => "In",
            Either::Right(_) => "Out",
        };
        write!(f, "DirWire({}, {}({}))", self.0, dir, self.1.index())
    }
}

impl<N> DirWire<N> {
    /// Create a new DirWire.
    fn new(node: N, port: Port) -> Self {
        DirWire(node, port)
    }

    /// Reverse the direction of the wire.
    pub(crate) fn reverse(self) -> Self {
        let index = self.1.index();
        let port = match self.1.as_directed() {
            Either::Left(_in) => OutgoingPort::from(index).into(),
            Either::Right(_out) => IncomingPort::from(index).into(),
        };
        DirWire::new(self.0, port)
    }
}

impl<N: HugrNode> From<Wire<N>> for DirWire<N> {
    fn from(wire: Wire<N>) -> Self {
        DirWire(wire.node(), wire.source().into())
    }
}
impl<N: HugrNode> From<(N, OutgoingPort)> for DirWire<N> {
    fn from((node, port): (N, OutgoingPort)) -> Self {
        DirWire(node, port.into())
    }
}
impl<N: HugrNode> From<(N, IncomingPort)> for DirWire<N> {
    fn from((node, port): (N, IncomingPort)) -> Self {
        DirWire(node, port.into())
    }
}
impl<N: HugrNode> TryFrom<DirWire<N>> for Wire<N> {
    type Error = hugr::hugr::HugrError;

    fn try_from(value: DirWire<N>) -> Result<Self, Self::Error> {
        let out_port = value.1.as_outgoing()?;
        Ok(Wire::new(value.0, out_port))
    }
}
impl<N: HugrNode> TryFrom<DirWire<N>> for (N, IncomingPort) {
    type Error = hugr::hugr::HugrError;

    fn try_from(value: DirWire<N>) -> Result<Self, Self::Error> {
        let in_port = value.1.as_incoming()?;
        Ok((value.0, in_port))
    }
}

fn connect<N>(
    new_dfg: &mut impl Container,
    w1: &DirWire<Node>,
    w2: &DirWire<Node>,
) -> Result<(), ModifierResolverErrors<N>> {
    let (n_o, p_o, n_i, p_i) = match (w1.1.as_directed(), w2.1.as_directed()) {
        (Either::Right(p_o), Either::Left(p_i)) => (w1.0, p_o, w2.0, p_i),
        (Either::Left(p_i), Either::Right(p_o)) => (w2.0, p_o, w1.0, p_i),
        _ => {
            return Err(ModifierResolverErrors::unreachable(format!(
                "Cannot connect the wires with the same direction: {} -> {}",
                w1, w2
            )));
        }
    };
    new_dfg.hugr_mut().connect(n_o, p_o, n_i, p_i);
    Ok(())
}

/// Connect a wire to a node by its number, returning the other side of the connection.
fn connect_by_num(
    new_dfg: &mut impl Dataflow,
    dw: &DirWire<Node>,
    node: Node,
    num: usize,
) -> DirWire<Node> {
    let dw_node = dw.0;
    match dw.1.as_directed() {
        Either::Left(incoming) => {
            new_dfg.hugr_mut().connect(node, num, dw_node, incoming);
            (node, IncomingPort::from(num)).into()
        }
        Either::Right(outgoing) => {
            new_dfg.hugr_mut().connect(dw_node, outgoing, node, num);
            (node, OutgoingPort::from(num)).into()
        }
    }
}

trait PortExt {
    fn shift(self, offset: usize) -> Self;
}
impl PortExt for Port {
    fn shift(self, offset: usize) -> Self {
        Port::new(self.direction(), self.index() + offset)
    }
}
impl PortExt for IncomingPort {
    fn shift(self, offset: usize) -> Self {
        IncomingPort::from(self.index() + offset)
    }
}
impl PortExt for OutgoingPort {
    fn shift(self, offset: usize) -> Self {
        OutgoingPort::from(self.index() + offset)
    }
}
impl<N> PortExt for DirWire<N> {
    fn shift(self, offset: usize) -> Self {
        DirWire(self.0, self.1.shift(offset))
    }
}

/// Replacement endpoints in the order of the original node's input and output ports.
/// Under dagger, an entry in `incoming` can be an output of the replacement,
/// and an entry in `outgoing` can be an input.
pub struct PortVector<N = Node> {
    incoming: Vec<DirWire<N>>,
    outgoing: Vec<DirWire<N>>,
}
impl<N: HugrNode> PortVector<N> {
    fn from_single_node(
        n: N,
        inputs: impl Iterator<Item = usize>,
        outputs: impl Iterator<Item = usize>,
    ) -> Self {
        let incoming = inputs.map(|p| (n, IncomingPort::from(p)).into()).collect();
        let outgoing = outputs.map(|p| (n, OutgoingPort::from(p)).into()).collect();
        PortVector { incoming, outgoing }
    }
    fn port_vector_rev(
        n: N,
        inputs: impl Iterator<Item = usize>,
        outputs: impl Iterator<Item = usize>,
        iter: impl Iterator<Item = usize>,
    ) -> Self {
        let iter = iter.collect::<Vec<_>>();
        let incoming = inputs
            .map(|p| {
                if iter.contains(&p) {
                    (n, OutgoingPort::from(p)).into()
                } else {
                    (n, IncomingPort::from(p)).into()
                }
            })
            .collect();
        let outgoing = outputs
            .map(|p| {
                if iter.contains(&p) {
                    (n, IncomingPort::from(p)).into()
                } else {
                    (n, OutgoingPort::from(p)).into()
                }
            })
            .collect();
        PortVector { incoming, outgoing }
    }
}

/// Traces modifier chains and builds their replacement function definitions.
/// Each body has its own wire correspondence map. Generated definitions can
/// be reused across bodies and call sites.
pub struct ModifierResolver<N: HugrNode = Node> {
    /// Current accumulated modifiers.
    modifiers: CombinedModifier<N>,
    /// Maps original endpoints in the current body to zero or more replacement
    /// endpoints. Under dagger, a quantum input can map to an output and vice versa.
    corresp_map: HashMap<DirWire<N>, Vec<DirWire>>,
    /// Latest output wire for each control qubit in the body being built.
    controls: Vec<Wire>,
    /// The worklist of nodes to be processed.
    /// This is needed to avoid modifying a node that is generated during the process.
    worklist: VecDeque<N>,
    /// Static edges to be added after insertion of a subgraph.
    /// Multiple calls can reference the same function node, so each source
    /// maps to every copied static input that must be reconnected.
    call_map: HashMap<N, Vec<(Node, IncomingPort)>>,
    /// Original functions for which the resolver generated modified replacements.
    modified_functions: HashSet<N>,
    /// Reserved or completed implementations keyed by original function and the
    /// control-array layout, dagger flag, and exponent count.
    /// Entries are inserted before transforming bodies so recursive calls can
    /// reference the function currently being generated.
    modified_impls: HashMap<(N, ModifierCacheKey), N>,
    /// Cached adapters from the resolver's controls-first ABI to custom controls-last functions.
    custom_adapters: HashMap<(N, N, ModifierCacheKey), N>,
    /// Custom implementations and retained callees needing body discovery.
    new_callees: Vec<N>,
    /// Analyser used to find qubits in types. Used to check when a type carries quantum data.
    qubit_finder: TypeUnpacker,
    /// Indicate whether the extension op being modified is targeted by some
    /// StateOrder edge.
    insert_state_order_edges: bool,
}

impl<N: HugrNode> ModifierResolver<N> {
    /// Create a new modifier resolver.
    fn new() -> Self {
        ModifierResolver {
            modifiers: CombinedModifier::default(),
            corresp_map: HashMap::default(),
            controls: Vec::default(),
            worklist: VecDeque::default(),
            call_map: HashMap::default(),
            modified_functions: HashSet::default(),
            modified_impls: HashMap::default(),
            custom_adapters: HashMap::default(),
            new_callees: Vec::new(),
            qubit_finder: TypeUnpacker::for_qubits(),
            insert_state_order_edges: false,
        }
    }
}

impl<N: HugrNode> Default for ModifierResolver<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Possible errors that can occur during the modifier resolution process.
#[derive(Debug, derive_more::Display, derive_more::Error, derive_more::From)]
#[non_exhaustive]
pub enum ModifierResolverErrors<N = Node> {
    /// The head of a modifier chain is not a loaded function.
    #[display(
        "Malformed modifier chain: head node {_0} must be a LoadFunction. Found {_1} instead."
    )]
    MalformedChainHead(N, OpType),
    /// The modifier cannot be applied to the node.
    #[display("Modifier cannot be applied to the node {_0} of type {_1}")]
    ModifierNotApplicable(N, OpType),
    /// Error if the new hugr is not built properly.
    #[display("{_0}")]
    #[from]
    BuildError(BuildError),
    /// Error that is caused by a bug in this resolver which should be unreachable.
    #[display("Unreachable error: {msg}")]
    Unreachable {
        /// The message of the unreachable error.
        msg: String,
    },
    /// Modifier applied to a node that cannot be modified.
    #[display("The node {node} of type {optype} cannot be modified: {msg}")]
    UnResolvable {
        /// The node that cannot be modified.
        node: N,
        /// The operation type that cannot be modified.
        optype: OpType,
        /// The message of the unresolvable error.
        msg: String,
    },
    /// The node cannot be modified.
    #[display("Modification by {_0:?} is not defined for the node {_1}")]
    Unimplemented(Modifier, OpType),
    /// The power modifier is not supported.
    #[display("Found power modifier in node: {node}. Power modifier is not supported yet.")]
    PowerModifierNotSupported {
        /// The `power` node
        node: N,
    },
}

impl<N> ModifierResolverErrors<N> {
    /// Create an unreachable error.
    fn unreachable(msg: impl Into<String>) -> Self {
        Self::Unreachable { msg: msg.into() }
    }

    /// Create an unresolvable error.
    fn unresolvable(node: N, msg: impl Into<String>, optype: OpType) -> Self {
        Self::UnResolvable {
            node,
            optype,
            msg: msg.into(),
        }
    }
}

// Utility functions for ModifierResolver
impl<N: HugrNode> ModifierResolver<N> {
    fn modifiers_mut(&mut self) -> &mut CombinedModifier<N> {
        &mut self.modifiers
    }
    fn modifiers(&self) -> &CombinedModifier<N> {
        &self.modifiers
    }
    fn control_num(&self) -> usize {
        self.modifiers.control
    }
    fn controls(&mut self) -> &mut Vec<Wire> {
        &mut self.controls
    }
    fn controls_ref(&self) -> &Vec<Wire> {
        &self.controls
    }
    fn worklist(&mut self) -> &mut VecDeque<N> {
        &mut self.worklist
    }
    fn corresp_map(&mut self) -> &mut HashMap<DirWire<N>, Vec<DirWire>> {
        &mut self.corresp_map
    }
    fn call_map(&mut self) -> &mut HashMap<N, Vec<(Node, IncomingPort)>> {
        &mut self.call_map
    }

    fn call_map_insert(&mut self, source: N, target: (Node, IncomingPort)) {
        self.call_map().entry(source).or_default().push(target);
    }

    fn with_state_order_edges<T>(
        &mut self,
        insert_state_order_edges: bool,
        f: impl FnOnce(&mut Self) -> T,
    ) -> T {
        let previous =
            std::mem::replace(&mut self.insert_state_order_edges, insert_state_order_edges);
        let result = f(self);
        self.insert_state_order_edges = previous;
        result
    }

    fn should_insert_state_order_edges(&self) -> bool {
        self.insert_state_order_edges
    }

    fn signature_has_quantum_data(&self, signature: &Signature) -> bool {
        signature
            .input
            .iter()
            .chain(signature.output.iter())
            .any(|ty| self.qubit_finder.contains_element_type(ty))
    }

    fn with_worklist<T>(&mut self, worklist: VecDeque<N>, f: impl FnOnce(&mut Self) -> T) -> T {
        let worklist = mem::replace(self.worklist(), worklist);
        let r = f(self);
        *self.worklist() = worklist;
        r
    }

    fn with_modifiers<T>(
        &mut self,
        modifiers: CombinedModifier<N>,
        f: impl FnOnce(&mut Self) -> T,
    ) -> T {
        let modifiers = mem::replace(self.modifiers_mut(), modifiers);
        let r = f(self);
        *self.modifiers_mut() = modifiers;
        r
    }

    fn with_no_power_inputs<T>(&mut self, f: impl FnOnce(&mut Self) -> T) -> T {
        let exponent_inputs = mem::take(&mut self.modifiers_mut().exponent_inputs);
        let r = f(self);
        self.modifiers_mut().exponent_inputs = exponent_inputs;
        r
    }

    fn with_ancilla<T>(
        &mut self,
        wire: &mut Wire<Node>,
        ancilla: &mut Vec<Wire<Node>>,
        f: impl FnOnce(&mut Self, &mut Vec<Wire<Node>>) -> T,
    ) -> T {
        ancilla.push(*wire);
        let r = f(self, ancilla);
        *wire = ancilla.pop().unwrap();
        r
    }

    fn pop_control(&mut self) -> Option<Wire<Node>> {
        if let Some(c) = self.controls().pop() {
            self.modifiers.control -= 1;
            Some(c)
        } else {
            None
        }
    }

    fn push_control(&mut self, c: Wire<Node>) {
        self.controls().push(c);
        self.modifiers.control += 1;
    }

    /// Register a correspondence from old to new wire, retaining distinct targets.
    fn map_insert(
        &mut self,
        old: DirWire<N>,
        new: DirWire,
    ) -> Result<(), ModifierResolverErrors<N>> {
        let existing = self.corresp_map().entry(old).or_default();
        // Rewriting can split one node into several replacements. For example,
        // two modified calls sharing a LoadFunction get separate loaders; both
        // must inherit the original loader's order dependencies.
        if !existing.contains(&new) {
            existing.push(new);
        }
        Ok(())
    }

    /// Remember that old wire has no correspondence.
    /// This adds an entry with empty vector if not already present.
    /// Note that this does not overwrite existing entry.
    fn map_insert_none(&mut self, old: DirWire<N>) -> Result<(), ModifierResolverErrors<N>> {
        self.corresp_map().entry(old).or_default();
        Ok(())
    }

    fn map_get(&self, key: &DirWire<N>) -> Result<&Vec<DirWire>, ModifierResolverErrors<N>> {
        self.corresp_map
            .get(key)
            .ok_or(ModifierResolverErrors::unreachable(format!(
                "No correspondence for the wire: {}",
                key
            )))
    }

    fn forget_node(
        &mut self,
        h: &impl HugrView<Node = N>,
        n: N,
    ) -> Result<(), ModifierResolverErrors<N>> {
        // If a node has not registered correspondence, register None for all its ports.
        for port in h.all_node_ports(n) {
            let dw = DirWire(n, port);
            self.map_insert_none(dw)?;
        }
        Ok(())
    }

    /// This function adds a node to the builder that is not affected by the modifiers.
    fn add_node_no_modification(
        &mut self,
        h: &impl HugrView<Node = N>,
        old_n: N,
        op: impl Into<OpType>,
        new_dfg: &mut impl Container,
    ) -> Result<Node, ModifierResolverErrors<N>> {
        let node = new_dfg.add_child_node(op);
        let metadata = h.node_metadata_map(old_n);
        if !metadata.is_empty() {
            new_dfg
                .hugr_mut()
                .node_metadata_map_mut(node)
                .clone_from(metadata);
        }
        for port in h.all_node_ports(old_n) {
            self.map_insert(DirWire(old_n, port), DirWire(node, port))?;
        }
        Ok(node)
    }

    fn port_vector_dagger(
        &self,
        n: Node,
        inputs: impl Iterator<Item = usize>,
        outputs: impl Iterator<Item = usize>,
        iter: impl Iterator<Item = usize>,
    ) -> PortVector<Node> {
        if self.modifiers.dagger {
            PortVector::port_vector_rev(n, inputs, outputs, iter)
        } else {
            PortVector::from_single_node(n, inputs, outputs)
        }
    }

    fn add_edge_from_pv(
        &mut self,
        h: &impl HugrMut<Node = N>,
        n: N,
        pv: PortVector<Node>,
    ) -> Result<(), ModifierResolverErrors<N>> {
        let PortVector { incoming, outgoing } = pv;
        for (old_in, new) in (0..h.num_inputs(n)).map(IncomingPort::from).zip(incoming) {
            self.map_insert((n, old_in).into(), new)?
        }
        for (old_out, new) in (0..h.num_outputs(n)).map(OutgoingPort::from).zip(outgoing) {
            self.map_insert((n, old_out).into(), new)?
        }
        Ok(())
    }

    /// Add a node to the builder, plugging the control qubits to the first n-inputs and outputs.
    fn add_node_control(&mut self, new_dfg: &mut impl Container, op: impl Into<OpType>) -> Node {
        let node = new_dfg.add_child_node(op);
        for (i, ctrl) in self.controls().iter_mut().enumerate() {
            new_dfg
                .hugr_mut()
                .connect(ctrl.node(), ctrl.source(), node, i);
            *ctrl = Wire::new(node, i);
        }
        node
    }

    /// Connects all the wires in the builder.
    fn connect_all(
        &mut self,
        h: &impl HugrView<Node = N>,
        new_dfg: &mut impl Container,
        parent: N,
    ) -> Result<(), ModifierResolverErrors<N>> {
        for out_node in h.children(parent) {
            for out_port in h.node_outputs(out_node) {
                if self.modifiers.dagger
                    && h.get_optype(out_node).port_kind(out_port) == Some(EdgeKind::StateOrder)
                {
                    // TODO: see https://github.com/Quantinuum/tket2/issues/1893
                    // Currently, we just ignore StateOrder edges under dagger to avoid introducing loops
                    // between nodes.
                    // To avoid loosing important order edges during the resolution guppy already discard some
                    // operations (see https://github.com/Quantinuum/guppylang/commit/15215d1e13984573ca86db0fd07b51e90f0a6748)
                    continue;
                }
                for (in_node, in_port) in h.linked_inputs(out_node, out_port) {
                    for w1 in self.map_get(&(in_node, in_port).into())? {
                        for w2 in self.map_get(&(out_node, out_port).into())? {
                            connect(new_dfg, w1, w2)?
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

impl<N: HugrNode> ModifierResolver<N> {
    /// Check whether the node is an indirect call whose function input (port 0)
    /// is supplied by a modifier operation.
    /// Return an error if an indirect call's function input has no unique source.
    fn should_modify(
        &self,
        h: &impl HugrView<Node = N>,
        node: N,
    ) -> Result<bool, ModifierResolverErrors<N>> {
        // Check if the node is an indirect call.
        if !matches!(h.get_optype(node), OpType::CallIndirect(_)) {
            return Ok(false);
        }
        // Check if this indirect call is targeted by a modifier chain.
        let (maybe_a_modifier, _) = h
            .single_linked_output(node, 0)
            .expect("CallIndirect must have exactly one function input");
        Ok(Modifier::from_optype(h.get_optype(maybe_a_modifier)).is_some())
    }

    /// Resolve a modifier chain in place, starting with no enclosing modifiers.
    ///
    /// `indirect_call_node` is expected to be a `CallIndirect` node, as checked by `should_modify`.
    fn apply_modification(
        &mut self,
        hugr: &mut impl HugrMut<Node = N>,
        indirect_call_node: N,
    ) -> Result<(), ModifierResolverErrors<N>> {
        // Make sure that the modifiers are initially empty.
        assert_eq!(self.modifiers(), &CombinedModifier::default());

        let OpType::CallIndirect(mut new_call_op) = hugr.get_optype(indirect_call_node).clone()
        else {
            unreachable!("Expected CallIndirect");
        };

        // Modify the function loaded by the indirect call preserving the modifier state.
        let (trace, load_node, modified_fn, load_op, exponent_wires) = self.with_modifiers(
            self.modifiers().clone(),
            |this| -> Result<_, ModifierResolverErrors<N>> {
                // Collect the chain for cleanup while accumulating its modifiers.
                let mut trace = this.trace_indirect_call_to_load(hugr, indirect_call_node)?;
                let load_node = trace.pop().expect("modifier chain must end with a loader");
                // Modify the loaded function and prepare its replacement loader.
                let (modified_fn, load_op) = this.modify_load(hugr, load_node)?;

                let exponent_wires = this.modifiers().exponent_wires(hugr);
                this.append_power_inputs(&mut new_call_op.signature);
                Ok((trace, load_node, modified_fn, load_op, exponent_wires))
            },
        )?;

        let power_input_offset = new_call_op.signature.input_count() + 1 - exponent_wires.len();
        // Insert the new loader and call nodes. With no exponents, the new call is equal to the original one.
        let new_load_node = hugr.add_node_before(indirect_call_node, load_op);
        copy_all_metadata(hugr, load_node, new_load_node);
        let new_call_node = hugr.add_node_before(indirect_call_node, new_call_op);
        copy_all_metadata(hugr, indirect_call_node, new_call_node);
        hugr.connect(modified_fn, 0, new_load_node, 0);
        hugr.connect(new_load_node, 0, new_call_node, 0);

        // Transfer arguments and move StateOrder past the appended exponent inputs.
        for port in hugr.node_inputs(indirect_call_node).skip(1).collect_vec() {
            let new_port = if port.index() < power_input_offset {
                port
            } else {
                port.shift(exponent_wires.len())
            };
            // Connect old inputs to new call node
            for (source, source_port) in hugr.linked_outputs(indirect_call_node, port).collect_vec()
            {
                hugr.connect(source, source_port, new_call_node, new_port);
            }
        }
        // Connect exponent wires to new call node
        for (i, wire) in exponent_wires.iter().enumerate() {
            hugr.connect(
                wire.node(),
                wire.source(),
                new_call_node,
                power_input_offset + i,
            );
        }

        // Transfer results and outgoing order edges before removing the original call.
        for port in hugr.node_outputs(indirect_call_node).collect_vec() {
            for (target, target_port) in hugr.linked_inputs(indirect_call_node, port).collect_vec()
            {
                hugr.connect(new_call_node, port, target, target_port);
            }
        }
        hugr.remove_node(indirect_call_node);

        // Transfer order dependencies before removing the original loader.
        let old_op = hugr.get_optype(load_node);
        let old_input = old_op.other_input_port().unwrap();
        let old_output = old_op.other_output_port().unwrap();
        let predecessors = hugr.linked_outputs(load_node, old_input).collect_vec();
        let successors = hugr.linked_inputs(load_node, old_output).collect_vec();
        let new_op = hugr.get_optype(new_load_node);
        let new_input = new_op.other_input_port().unwrap();
        let new_output = new_op.other_output_port().unwrap();
        for (source, port) in predecessors {
            hugr.connect(source, port, new_load_node, new_input);
        }
        for (target, port) in successors {
            hugr.connect(new_load_node, new_output, target, port);
        }

        // Remove the modifier chain after replacing the call's loader.
        for node in trace {
            hugr.remove_node(node);
        }

        // Remove the old loader only if it has no remaining value consumers.
        if hugr.linked_inputs(load_node, 0).next().is_none() {
            hugr.remove_node(load_node);
        }

        Ok(())
    }

    /// Modifies a function signature to account for control qubits added by modifiers.
    ///
    /// # Arguments
    /// * `signature` - The function signature to modify
    /// * `flatten` - If true, control qubits are represented as individual `Qubit` types,
    ///   if false, control qubits are packed into arrays (used for function definitions).
    fn modify_signature(&self, signature: &mut Signature, flatten: bool) {
        let FuncTypeBase { input, output } = signature;

        if flatten {
            // Flattened mode: represent each control qubit as an individual Qubit type
            let n = self.control_num();
            input.to_mut().splice(0..0, iter::repeat_n(qb_t(), n));
            output.to_mut().splice(0..0, iter::repeat_n(qb_t(), n));
        } else {
            // Non-flattened mode: pack control qubits into arrays (used for function definitions)
            // Build array types for each control group: each element in accum_ctrl specifies
            // how many qubits should be grouped together in a single array
            let control_types = self
                .modifiers
                .accum_ctrl
                .iter()
                .map(|ctrls| array_type(*ctrls as u64, qb_t()))
                .collect::<Vec<_>>();

            // Insert the control array types at the beginning of the input signature
            // splice(0..0, ...) inserts elements at position 0 without removing anything
            input.to_mut().splice(0..0, control_types.iter().cloned());

            // Insert the same control array types at the beginning of the output signature
            output.to_mut().splice(0..0, control_types);
        }
    }

    /// Appends runtime exponent inputs required by the current modifiers.
    fn append_power_inputs(&self, signature: &mut Signature) {
        signature.input.to_mut().extend(iter::repeat_n(
            int_type(6),
            self.modifiers().num_exponents(),
        ));
    }

    // We take an arbitrary topological order of the circuit so that we can plug the control qubits
    // and pass around them in that order. This might not be ideal, as it may produce an inefficient order.
    fn modify_op(
        &mut self,
        h: &mut impl HugrMut<Node = N>,
        target_node: N,
        new_dfg: &mut impl Dataflow,
    ) -> Result<(), ModifierResolverErrors<N>> {
        let optype = &h.get_optype(target_node).clone();
        match optype {
            // Skip input/output nodes: it should be handled by its parent as it sets control qubits.
            OpType::Input(_) | OpType::Output(_) => {}
            // CFG
            OpType::CFG(cfg) => self.modify_cfg(h, target_node, cfg, new_dfg)?,
            // DFGs
            OpType::DFG(dfg) => self.modify_dfg(h, target_node, dfg, new_dfg)?,
            // TailLoop
            OpType::TailLoop(tail_loop) => {
                self.modify_tail_loop(h, target_node, tail_loop, new_dfg)?
            }
            // Conditional
            OpType::Conditional(conditional) => {
                self.modify_conditional(h, target_node, conditional, new_dfg)?
            }
            // Function calls
            OpType::Call(_) => self.modify_call(h, target_node, optype, new_dfg)?,
            // Indirect call
            OpType::CallIndirect(indir_call) => {
                self.modify_indirect_call(h, target_node, indir_call, new_dfg)?
            }
            // Load function
            OpType::LoadFunction(load) => {
                self.modify_load_function(h, target_node, load, new_dfg)?
            }
            // Operations
            OpType::ExtensionOp(_) => {
                self.modify_extension_op(h, target_node, optype, new_dfg)?;
            }
            OpType::Const(_) | OpType::LoadConstant(_) | OpType::OpaqueOp(_) | OpType::Tag(_) => {
                self.add_node_no_modification(h, target_node, optype.clone(), new_dfg)?;
            }

            // Invalid nodes
            OpType::FuncDefn(_) | OpType::FuncDecl(_) | OpType::Module(_) => {
                return Err(ModifierResolverErrors::unreachable(format!(
                    "Invalid node found inside modified function (OpType = {})",
                    optype.clone()
                )));
            }
            OpType::Case(_) => {
                return Err(ModifierResolverErrors::unreachable(
                    "Case cannot be directly modified.".to_string(),
                ));
            }

            // Not resolvable
            OpType::AliasDecl(_)
            | OpType::AliasDefn(_)
            | OpType::ExitBlock(_)
            | OpType::DataflowBlock(_) => {
                return Err(ModifierResolverErrors::unresolvable(
                    target_node,
                    "unmodifiable node found.".to_string(),
                    optype.clone(),
                ));
            }
            _ => {
                // Q. Maybe we should just ignore unknown operations?
                return Err(ModifierResolverErrors::unresolvable(
                    target_node,
                    "unknown operation.".to_string(),
                    optype.clone(),
                ));
            }
        }
        Ok(())
    }

    /// This function registers the correspondence of the data-flow ports of the old node to the new node.
    /// If the dagger is not applied, the ports are mapped directly.
    /// If the dagger is applied, the quantum input/output ports are swapped.
    /// Inputs:
    /// * `old_node`: the old node
    /// * `new_node`: the new node
    /// * `inputs`/`outputs`: the types of the input/output ports of the old node
    /// * `input_offset`/`output_offset`: the offset of the ports of the old and new node
    ///   - e.g., for IndirectCall, the first input port is the loaded function, which we want to ignore here.
    ///     So the `input_offset` is 1.
    /// * `new_offset`: the offset of the ports of the new node, especially the number of control qubits.
    ///
    /// The order of the resulting ports is determined as follows:
    /// - Every port is divided into quantum ports and non-quantum ports.
    /// - Until the first quantum port is reached, the non-quantum ports are wired in order.
    /// - When a quantum port is reached for both inputs and outputs,
    ///   if the dagger is applied, the quantum input is wired to the output,
    ///   and the quantum output is wired to the input until they reaches the next non-quantum port.
    /// - This is repeated until all ports are wired.
    ///
    /// For example, if the input types are `[qubit, int, qubit, qubit, int]` and
    /// the output types are `[qubit, array[qubit, _]]`,
    /// and the dagger is applied, the wiring is as follows:
    /// - input: [out0:qubit, in1:int, out1:array[qubit, _], in4:int]
    /// - output: [in0:qubit, in2:qubit, in3:qubit]
    ///
    /// This reverses everything that can contain qubits.
    // TODO: Handle state order edges.
    // (see https://github.com/Quantinuum/tket2/issues/1836)
    fn wire_node_inout<'a>(
        &mut self,
        old_node: N,
        new_node: Node,
        (inputs, outputs): (
            impl Iterator<Item = &'a Type>,
            impl Iterator<Item = &'a Type>,
        ),
        (input_offset, output_offset, new_offset): (usize, usize, usize),
    ) -> Result<(), ModifierResolverErrors<N>> {
        self.wire_inout(
            (old_node, old_node),
            (new_node, new_node),
            (inputs, outputs),
            (input_offset, output_offset, new_offset),
        )
    }

    /// Register StateOrder ports for a node that was rebuilt with a modified
    /// dataflow signature.
    fn wire_state_order(
        &mut self,
        old_node: N,
        old_op: &OpType,
        new_node: Node,
        new_op: &OpType,
    ) -> Result<(), ModifierResolverErrors<N>> {
        if old_op.other_input() == Some(EdgeKind::StateOrder)
            && new_op.other_input() == Some(EdgeKind::StateOrder)
        {
            self.map_insert(
                (old_node, old_op.other_input_port().unwrap()).into(),
                (new_node, new_op.other_input_port().unwrap()).into(),
            )?;
        }
        if old_op.other_output() == Some(EdgeKind::StateOrder)
            && new_op.other_output() == Some(EdgeKind::StateOrder)
        {
            self.map_insert(
                (old_node, old_op.other_output_port().unwrap()).into(),
                (new_node, new_op.other_output_port().unwrap()).into(),
            )?;
        }
        Ok(())
    }

    /// Registers how the old dataflow boundary ports correspond to ports on the rebuilt graph.
    ///
    /// `old_in` and `new_in` own the incoming ports described by `inputs`; `old_out` and
    /// `new_out` own the outgoing ports described by `outputs`. For an ordinary operation each
    /// pair contains the same node twice, while container boundaries may use separate input and
    /// output nodes.
    ///
    /// `input_offset` and `output_offset` skip leading structural ports that are not represented
    /// in the supplied type rows, such as the function operand of an indirect call. `new_offset`
    /// skips additional ports inserted only into the rebuilt graph, such as control qubits.
    ///
    /// Without a dagger, each port is mapped to the same relative position. With a dagger,
    /// non-quantum ports retain their direction and relative position, while quantum inputs and
    /// outputs are paired in occurrence order and mapped across the boundary. The dagger mapping
    /// requires the same number of quantum ports in `inputs` and `outputs`.
    fn wire_inout<'a>(
        &mut self,
        (old_in, old_out): (N, N),
        (new_in, new_out): (Node, Node),
        (inputs, outputs): (
            impl IntoIterator<Item = &'a Type>,
            impl IntoIterator<Item = &'a Type>,
        ),
        (input_offset, output_offset, new_offset): (usize, usize, usize),
    ) -> Result<(), ModifierResolverErrors<N>> {
        let inputs = inputs.into_iter().collect::<Vec<_>>();
        let outputs = outputs.into_iter().collect::<Vec<_>>();

        let old_input = |index| DirWire::from((old_in, IncomingPort::from(input_offset + index)));
        let old_output =
            |index| DirWire::from((old_out, OutgoingPort::from(output_offset + index)));
        let new_input = |index| {
            DirWire::from((
                new_in,
                IncomingPort::from(input_offset + new_offset + index),
            ))
        };
        let new_output = |index| {
            DirWire::from((
                new_out,
                OutgoingPort::from(output_offset + new_offset + index),
            ))
        };

        // If dagger is not applied, the ports are mapped directly.
        if !self.modifiers.dagger {
            for index in 0..inputs.len() {
                self.map_insert(old_input(index), new_input(index))?;
            }
            for index in 0..outputs.len() {
                self.map_insert(old_output(index), new_output(index))?;
            }
            return Ok(());
        }
        // Otherwise, we need to reverse only the quantum ports.
        // Classical ports remain forward-facing and retain their positions.
        for (index, ty) in inputs.iter().enumerate() {
            if !self.qubit_finder.contains_element_type(ty) {
                self.map_insert(old_input(index), new_input(index))?;
            }
        }
        for (index, ty) in outputs.iter().enumerate() {
            if !self.qubit_finder.contains_element_type(ty) {
                self.map_insert(old_output(index), new_output(index))?;
            }
        }

        let quantum_inputs = inputs
            .iter()
            .enumerate()
            .filter_map(|(index, ty)| self.qubit_finder.contains_element_type(ty).then_some(index))
            .collect::<Vec<_>>();

        let quantum_outputs = outputs
            .iter()
            .enumerate()
            .filter_map(|(index, ty)| self.qubit_finder.contains_element_type(ty).then_some(index))
            .collect::<Vec<_>>();

        if quantum_inputs.len() != quantum_outputs.len() {
            return Err(ModifierResolverErrors::unreachable(format!(
                "Cannot dagger a signature with incompatible quantum port layouts: \
                 {} quantum inputs and {} quantum outputs.",
                quantum_inputs.len(),
                quantum_outputs.len(),
            )));
        }

        // Quantum flow reverses while skipping classical holes.
        for (&input_index, &output_index) in quantum_inputs.iter().zip(&quantum_outputs) {
            self.map_insert(old_input(input_index), new_output(output_index))?;
            self.map_insert(old_output(output_index), new_input(input_index))?;
        }

        Ok(())
    }

    // WIP
    fn _wire_others(
        &mut self,
        n: N,
        n_optype: &OpType,
        node: Node,
        node_optype: &OpType,
    ) -> Result<(), ModifierResolverErrors<N>> {
        if let (Some(old), Some(new)) =
            (n_optype.other_input_port(), node_optype.other_input_port())
        {
            self.map_insert((n, old).into(), (node, new).into())?;
        }
        if let (Some(old), Some(new)) = (
            n_optype.other_output_port(),
            node_optype.other_output_port(),
        ) {
            self.map_insert((n, old).into(), (node, new).into())?;
        }
        Ok(())
    }

    fn modify_extension_op(
        &mut self,
        h: &impl HugrMut<Node = N>,
        op_node: N,
        optype: &OpType,
        new_dfg: &mut impl Dataflow,
    ) -> Result<(), ModifierResolverErrors<N>> {
        let signature = h.signature(op_node).unwrap();
        if self.controls().len() != self.control_num() {
            return Err(ModifierResolverErrors::unreachable(
                "Control qubits are not set correctly.".to_string(),
            ));
        }

        let tket_op = TketOp::from_optype(optype);
        let is_global_phase = tket_op.is_none() && GlobalPhase::from_optype(optype).is_some();
        // If no modification needed, just add the node.
        if self.control_num() == 0
            && !self.modifiers().dagger
            && (tket_op.is_some() || is_global_phase)
        {
            self.add_node_no_modification(h, op_node, optype.clone(), new_dfg)?;
            return Ok(());
        }

        if let Some(tket_op) = tket_op {
            let is_state_order_target = optype.other_input_port().is_some_and(|port| {
                optype.port_kind(port) == Some(EdgeKind::StateOrder)
                    && h.single_linked_output(op_node, port).is_some()
            });
            self.with_state_order_edges(is_state_order_target, |this| {
                let pv = this.modify_tket_op(op_node, tket_op, new_dfg, &mut vec![])?;
                this.add_edge_from_pv(h, op_node, pv)
            })
        } else if is_global_phase {
            let inputs = self.modify_global_phase(op_node, true, new_dfg, &mut vec![])?;
            self.corresp_map().insert(
                (op_node, IncomingPort::from(0)).into(),
                inputs.into_iter().map(Into::into).collect(),
            );
            Ok(())
        } else if Modifier::from_optype(optype).is_some() {
            self.forget_node(h, op_node)
        } else if self.modify_array_op(h, op_node, optype, new_dfg)?
            || self.try_array_convert(h, op_node, optype, new_dfg)?
            || self.modify_tuple_op(h, op_node, optype, new_dfg)?
        {
            Ok(())
        } else if !self.signature_has_quantum_data(&signature) {
            self.add_node_no_modification(h, op_node, optype.clone(), new_dfg)?;
            Ok(())
        } else {
            // Some other Hugr extension operation.
            // Here, we do not know what is the modified version.
            Err(ModifierResolverErrors::unresolvable(
                op_node,
                "unknown quantum operation.",
                optype.clone(),
            ))
        }
    }

    /// Try to modify `MakeTuple` / `UnpackTuple` operations carrying qubits.
    fn modify_tuple_op(
        &mut self,
        h: &impl HugrMut<Node = N>,
        n: N,
        optype: &OpType,
        new_dfg: &mut impl Dataflow,
    ) -> Result<bool, ModifierResolverErrors<N>> {
        let (row, reversed): (_, OpType) = if let Some(op) = optype.cast::<MakeTuple>() {
            (op.0.clone(), UnpackTuple::new(op.0).into())
        } else if let Some(op) = optype.cast::<UnpackTuple>() {
            (op.0.clone(), MakeTuple::new(op.0).into())
        } else {
            // Not a tuple operation, skip.
            return Ok(false);
        };

        let num_quantum = row
            .iter()
            .filter(|ty| self.qubit_finder.contains_element_type(ty))
            .count();
        if num_quantum == 0 {
            // Take existing classical path instead (`modify_dataflow_op`).
            return Ok(false);
        }

        if !self.modifiers.dagger {
            // Without dagger, just add the node without modification.
            self.add_node_no_modification(h, n, optype.clone(), new_dfg)?;
            return Ok(true);
        }

        if num_quantum != row.len() {
            // Mixing quantum and classical elements in a tuple under a dagger is not
            // resolvable, because it isn't clear how you would reserve the order for
            // quantum elements while keeping it unchanged for classical elements.
            return Err(ModifierResolverErrors::unresolvable(
                n,
                "tuple mixing quantum and classical elements cannot be daggered.",
                optype.clone(),
            ));
        }

        // Under dagger, reverse the tuple operation and all its ports.
        let node = add_node_with_metadata(new_dfg, reversed, h.node_metadata_map(n));
        for port in h.all_node_ports(n) {
            self.map_insert(DirWire(n, port), DirWire::new(node, port).reverse())?;
        }
        Ok(true)
    }

    /// Returns a row with modifier controls in the layout expected by a CFG edge.
    fn cfg_control_types(&self, mut row: hugr::types::TypeRow) -> hugr::types::TypeRow {
        let control_num = self.control_num();
        if control_num == 0 {
            return row;
        }

        let types = row.to_mut();
        types.reserve(control_num);
        types.extend(iter::repeat_n(qb_t(), control_num));
        row
    }

    /// Modifies a CFG. Dagger is supported for single node CFGs only.
    fn modify_cfg(
        &mut self,
        h: &mut impl HugrMut<Node = N>,
        cfg_node: N,
        cfg: &CFG,
        new_dfg: &mut impl Container,
    ) -> Result<(), ModifierResolverErrors<N>> {
        let children: Vec<N> = h
            .children(cfg_node)
            .filter(|child| h.get_optype(*child).is_dataflow_block())
            .collect();
        // NOTE: Up to now we support dagger only on CFG with a single node. We may relax this restriction in the future.
        if children.len() != 1 && self.modifiers().dagger {
            return Err(ModifierResolverErrors::unresolvable(
                cfg_node,
                "CFG with more than one node cannot be daggered.".to_string(),
                cfg.clone().into(),
            ));
        }

        // CFGs always thread controls as carried values after block data.
        let signature = Signature::new(
            self.cfg_control_types(cfg.signature.input.clone()),
            self.cfg_control_types(cfg.signature.output.clone()),
        );
        let mut new_cfg = CFGBuilder::new(signature)?;

        // Preserve metadata on the rebuilt CFG and its automatically created exit block.
        let old_exit = h
            .children(cfg_node)
            .find(|&node| h.get_optype(node).is_exit_block())
            .unwrap();
        for (old, new) in [
            (cfg_node, new_cfg.container_node()),
            (old_exit, new_cfg.exit_block().node()),
        ] {
            new_cfg
                .hugr_mut()
                .node_metadata_map_mut(new)
                .clone_from(h.node_metadata_map(old));
        }

        let mut bb_map = HashMap::new();
        // Rebuild each basic block with modified body and adjusted block IO.
        for (i, old_bb) in children.iter().copied().enumerate() {
            let OpType::DataflowBlock(old_block) = h.get_optype(old_bb).clone() else {
                return Err(ModifierResolverErrors::unreachable(
                    "Non-basic-block node found while modifying CFG.".to_string(),
                ));
            };

            let input = self.cfg_control_types(old_block.inputs.clone());
            let other_outputs = self.cfg_control_types(old_block.other_outputs.clone());
            let sum_rows = old_block.sum_rows.clone();
            let mut new_bb = if i == 0 {
                new_cfg.entry_builder(sum_rows, other_outputs)?
            } else {
                new_cfg.block_builder(input, sum_rows, other_outputs)?
            };
            self.modify_dfg_body(h, old_bb, &mut new_bb)?;
            let new_bb_id = new_bb.finish_sub_container()?;
            bb_map.insert(old_bb, new_bb_id);
        }

        // Recreate the original CFG branch graph over the rebuilt blocks.
        for old_bb in children.iter().copied() {
            let OpType::DataflowBlock(old_block) = h.get_optype(old_bb) else {
                return Err(ModifierResolverErrors::unreachable(
                    "Non-basic-block node found while connecting CFG branches.".to_string(),
                ));
            };
            let new_bb = bb_map.get(&old_bb).ok_or_else(|| {
                ModifierResolverErrors::unreachable("Missing modified basic block.".to_string())
            })?;
            for branch in 0..old_block.sum_rows.len() {
                let (successor, _) = h
                    .linked_inputs(old_bb, OutgoingPort::from(branch))
                    .exactly_one()
                    .map_err(|_| {
                        ModifierResolverErrors::unreachable(format!(
                            "Expected one successor for CFG block branch {branch}."
                        ))
                    })?;
                let new_successor = if let Some(successor) = bb_map.get(&successor) {
                    *successor
                } else if matches!(h.get_optype(successor), OpType::ExitBlock(_)) {
                    new_cfg.exit_block()
                } else {
                    return Err(ModifierResolverErrors::unreachable(
                        "CFG branch successor is neither a basic block nor the exit block."
                            .to_string(),
                    ));
                };
                new_cfg.branch(new_bb, branch, &new_successor)?;
            }
        }

        let new_node = self.insert_sub_dfg(new_dfg, new_cfg)?;

        self.wire_node_inout(
            cfg_node,
            new_node,
            (cfg.signature.input.iter(), cfg.signature.output.iter()),
            (0, 0, 0),
        )?;
        self.wire_state_order(
            cfg_node,
            h.get_optype(cfg_node),
            new_node,
            new_dfg.hugr().get_optype(new_node),
        )?;

        // Expose the controls after the CFG boundary data.
        let input_offset = cfg.signature.input.len();
        let output_offset = cfg.signature.output.len();
        for (i, c) in self.controls().iter_mut().enumerate() {
            new_dfg
                .hugr_mut()
                .connect(c.node(), c.source(), new_node, input_offset + i);
            *c = Wire::new(new_node, OutgoingPort::from(output_offset + i));
        }

        Ok(())
    }
}

/// Add a child node and preserve the source operation's metadata.
fn add_node_with_metadata(
    builder: &mut impl Container,
    op: impl Into<OpType>,
    metadata: &NodeMetadataMap,
) -> Node {
    let node = builder.add_child_node(op);
    if !metadata.is_empty() {
        builder
            .hugr_mut()
            .node_metadata_map_mut(node)
            .clone_from(metadata);
    }
    node
}

/// Copy all metadata when replacing a node in the same HUGR.
fn copy_all_metadata<H: HugrMut>(h: &mut H, source: H::Node, replacement: H::Node) {
    let metadata = h.node_metadata_map(source).clone();
    if !metadata.is_empty() {
        *h.node_metadata_map_mut(replacement) = metadata;
    }
}

/// Returns the direct child of the module root that contains `node`.
///
/// If `node` is not contained under the module root, returns `None`.
fn module_child_containing<N: HugrNode>(h: &impl HugrView<Node = N>, node: N) -> Option<N> {
    let mut child = node;
    while let Some(parent) = h.get_parent(child) {
        if parent == h.module_root() {
            return Some(child);
        }
        child = parent;
    }
    None
}

/// Returns whether `func` has any static target outside `candidates`.
///
/// Functions without readable static targets are treated as used outside the
/// candidate set, so they are preserved.
fn has_static_use_outside_candidates<N: HugrNode>(
    h: &impl HugrView<Node = N>,
    func: N,
    candidates: &HashSet<N>,
) -> bool {
    let Some(mut targets) = h.static_targets(func) else {
        return true;
    };
    // Return true if:
    // - any static target is outside the candidate set, or
    // - any static target is not contained under the module root
    targets.any(|(target, _)| {
        module_child_containing(h, target)
            .is_none_or(|target_owner| !candidates.contains(&target_owner))
    })
}

/// Returns static dependencies of `func` that are also in `candidates`.
fn candidate_static_dependencies<N: HugrNode>(
    h: &impl HugrView<Node = N>,
    func: N,
    candidates: &HashSet<N>,
) -> Vec<N> {
    h.descendants(func)
        .filter_map(|node| h.static_source(node))
        .filter(|target| candidates.contains(target))
        .collect_vec()
}

/// Removes generated modified functions that are no longer reachable.
///
/// A candidate is kept if it is the entrypoint's containing function, is not
/// removable under `scope`, is used from outside the candidate set, or is a
/// static dependency of another kept candidate.
fn remove_unused_modified_functions<N: HugrNode>(
    h: &mut impl HugrMut<Node = N>,
    modified_functions: &HashSet<N>,
    scope: &PassScope,
) {
    let mut candidates = modified_functions
        .iter()
        .copied()
        .filter(|func| {
            h.contains_node(*func)
                && h.get_optype(*func).as_func_defn().is_some()
                && scope.in_scope(h, *func) == InScope::Yes
        })
        .collect::<HashSet<_>>();

    // Removing the function containing the entrypoint would leave an invalid HUGR.
    if let Some(entrypoint_owner) = module_child_containing(h, h.entrypoint()) {
        candidates.remove(&entrypoint_owner);
    }

    let mut live = candidates
        .iter()
        .copied()
        .filter(|func| has_static_use_outside_candidates(h, *func, &candidates))
        .collect::<HashSet<_>>();
    let mut worklist = live.iter().copied().collect::<VecDeque<_>>();

    while let Some(func) = worklist.pop_front() {
        for dependency in candidate_static_dependencies(h, func, &candidates) {
            if live.insert(dependency) {
                worklist.push_back(dependency);
            }
        }
    }

    let unused = candidates.difference(&live).copied().collect_vec();

    for func in unused {
        if h.contains_node(func) {
            h.remove_subtree(func);
        }
    }
}

/// Resolve modifiers reachable from the root selected by `scope`.
///
/// Rewrites record selected custom implementations and retained callees, so
/// discovery can expand to their bodies without revisiting previously explored functions.
/// Cleanup removes unused originals only when `scope` permits their removal.
/// Does nothing when the scope has no root.
pub fn resolve_modifier(
    h: &mut impl HugrMut<Node = Node>,
    scope: &PassScope,
) -> Result<(), ModifierResolverErrors<Node>> {
    let Some(root) = scope.root(h) else {
        return Ok(());
    };

    match scope {
        PassScope::Global(_) => {
            // Global scopes always select the module root.
            assert!(h.get_optype(root).is_module());
            let mut preserved = scope.preserve_interface(h).collect::<FxHashSet<_>>();
            // A nested entrypoint is preserved without preserving its containing function.
            // Include that function so discovery reaches the entrypoint's modifiers.
            preserved.extend(module_child_containing(h, h.entrypoint()));
            let entry_points = h
                .children(root)
                .filter(|&node| h.get_optype(node).is_func_defn())
                .filter(|f| preserved.contains(f))
                .collect_vec();
            resolve_modifier_from_entrypoints(h, entry_points, scope)
        }
        PassScope::EntrypointFlat | PassScope::EntrypointRecursive => {
            // If the scope is not global, just use the root as entry point
            resolve_modifier_from_entrypoints(h, [root], scope)
        }
    }
}

/// Resolve modifiers reachable from the supplied entry points.
///
/// Traverses entrypoint subtrees, direct callees, and loaded functions with
/// non-modifier consumers. Rewrites are applied after each discovery round,
/// then selected custom implementations and retained callees are explored.
///
/// Removes unused original functions replaced during resolution, respecting
/// `scope` when removing functions. Validates the resulting HUGR before returning.
fn resolve_modifier_from_entrypoints(
    h: &mut impl HugrMut<Node = Node>,
    entry_points: impl IntoIterator<Item = Node>,
    scope: &PassScope,
) -> Result<(), ModifierResolverErrors<Node>> {
    let entry_points = entry_points.into_iter().collect_vec();
    let mut resolver = ModifierResolver::new();

    let mut worklist: VecDeque<_> = entry_points.iter().copied().collect();
    let mut added_functions = entry_points
        .iter()
        .copied()
        .filter(|&node| h.get_optype(node).is_func_defn() || h.get_optype(node).is_func_decl())
        .collect::<FxHashSet<_>>();

    while !worklist.is_empty() {
        // Collect calls before rewriting any bodies.
        let mut nodes_to_modify = BTreeSet::new();

        while let Some(node) = worklist.pop_front() {
            for child in h.children(node) {
                if (h.get_optype(child).is_func_decl() || h.get_optype(child).is_func_defn())
                    && !added_functions.insert(child)
                {
                    continue;
                }
                worklist.push_back(child);
            }

            if resolver.should_modify(h, node)? {
                nodes_to_modify.insert(node);
            }

            // Follow direct callees and loaded functions with a non-modifier consumer.
            let maybe_function = match h.get_optype(node) {
                OpType::Call(_) => h.static_source(node),
                OpType::LoadFunction(_) => {
                    // A load used only by modifiers is handled when building replacements.
                    if h.linked_inputs(node, 0).all(|(consumer, _)| {
                        Modifier::from_optype(h.get_optype(consumer)).is_some()
                    }) {
                        continue;
                    }
                    h.static_source(node)
                }
                _ => None,
            };

            // Track queued callees to stop recursive calls from repeatedly expanding them.
            if let Some(function) = maybe_function
                && added_functions.insert(function)
            {
                worklist.push_back(function);
            }
        }

        for node in nodes_to_modify {
            resolver.apply_modification(h, node)?;
        }

        // Explore selected custom implementations and retained callees.
        for function in resolver.new_callees.drain(..) {
            if added_functions.insert(function) {
                worklist.push_back(function);
            }
        }
    }

    // Remove only original functions for which this resolver generated modified
    // replacements, and only when no remaining non-obsolete function uses them.
    remove_unused_modified_functions(h, &resolver.modified_functions, scope);

    h.validate()
        .map_err(|e| ModifierResolverErrors::BuildError(e.into()))?;

    Ok(())
}

// Definitions of helpers for tests
#[cfg(test)]
mod tests {

    use std::{fs, io::BufReader, path::Path};

    use cool_asserts::assert_matches;
    use hugr::{
        Hugr,
        builder::{DataflowSubContainer, HugrBuilder, ModuleBuilder},
        ops::{
            CallIndirect, ExtensionOp,
            handle::{FuncID, NodeHandle},
        },
        std_extensions::collections::array::ArrayOpBuilder,
        type_row,
        types::{Term, TypeBound},
    };

    use hugr_core::Visibility;

    use crate::{
        TketOp,
        extension::modifier::{CONTROL_OP_ID, DAGGER_OP_ID, MODIFIER_EXTENSION},
        metadata,
        passes::{
            ComposablePass, ModifierResolverPass, WithScope, composable::Preserve,
            force_order::force_order,
        },
    };

    use super::*;

    pub(crate) trait SetUnitary {
        fn set_unitary(&mut self);
    }
    impl<T: Container> SetUnitary for T {
        fn set_unitary(&mut self) {
            let node = self.container_node();
            self.hugr_mut()
                .set_metadata::<metadata::UnitaryFlags>(node, 7);
        }
    }

    #[test]
    fn modify_op_rejects_unmodifiable_dataflow_block() {
        let mut cfg = CFGBuilder::new(Signature::new_endo([qb_t()])).unwrap();
        let block = {
            let mut block = cfg
                .entry_builder(vec![type_row![]], [qb_t()].into())
                .unwrap();
            let qubit = block.input_wires().next().unwrap();
            let branch = block.make_sum(0, [type_row![]], []).unwrap();
            block.finish_with_outputs(branch, [qubit]).unwrap()
        };
        let block_node = block.node();
        cfg.branch(&block, 0, &cfg.exit_block()).unwrap();

        let mut h = cfg.finish_hugr().unwrap();
        let block_optype = h.get_optype(block_node).clone();

        let mut module = ModuleBuilder::new();
        let mut new_fn = module
            .define_function("new", Signature::new_endo([qb_t()]))
            .unwrap();
        let error = ModifierResolver::new()
            .modify_op(&mut h, block_node, &mut new_fn)
            .unwrap_err();

        assert_matches!(
            error,
            ModifierResolverErrors::UnResolvable { node, msg, optype } => {
                assert_eq!(node, block_node);
                assert_eq!(msg, "unmodifiable node found.");
                assert_eq!(optype, block_optype);
            }
        );
    }

    /// Helper that builds a test hugr with a modifier chain and runs the resolver on it.
    ///
    /// The graph it constructs looks like:
    /// ```text
    /// LoadFunction(foo) -> [Dagger?] -> Control -> CallIndirect
    /// ```
    /// where `foo` is supplied by the caller.
    ///
    /// Parameters:
    /// * `target_num`  – number of plain qubit (target) arguments that `foo` accepts.
    /// * `ctrl_num`  – number of control qubits to wrap around `foo`.
    /// * `foo`  – closure that inserts the function-under-test into the module and
    ///   returns its `FuncID`.
    /// * `dagger`  – if `true`, a `Dagger` modifier is inserted before the `Control`
    ///   modifier, so the full chain is `Dagger → Control`.
    pub(crate) fn test_modifier_resolver(
        target_num: usize,
        ctrl_num: u64,
        foo: impl FnOnce(&mut ModuleBuilder<Hugr>, usize) -> FuncID<true>,
        dagger: bool,
    ) {
        let _ = resolved_modifier_test_hugr(target_num, ctrl_num, foo, dagger);
    }

    pub(crate) fn resolved_modifier_test_hugr(
        target_num: usize,
        ctrl_num: u64,
        foo: impl FnOnce(&mut ModuleBuilder<Hugr>, usize) -> FuncID<true>,
        dagger: bool,
    ) -> Hugr {
        let (mut h, foo_node) = modifier_test_hugr(target_num, ctrl_num, foo, dagger);

        test_resolve(&mut h);

        // We check that the original function node has been removed in the resolved hugr
        assert!(!h.contains_node(foo_node));

        // The resolved hugr must still be structurally valid.
        assert_matches!(h.validate(), Ok(()));

        h
    }

    pub(crate) fn modifier_test_hugr(
        target_num: usize,
        ctrl_num: u64,
        foo: impl FnOnce(&mut ModuleBuilder<Hugr>, usize) -> FuncID<true>,
        dagger: bool,
    ) -> (Hugr, Node) {
        // --- Build the module ---
        let mut module = ModuleBuilder::new();

        // Signature used by the CallIndirect node:
        // inputs/outputs are [array<qubit, ctrl_num>, qubit × target_num] (endomorphic).
        let call_sig = Signature::new_endo(
            [array_type(ctrl_num, qb_t())]
                .into_iter()
                .chain(iter::repeat_n(qb_t(), target_num))
                .collect::<Vec<_>>(),
        );

        // Signature of the "main" function that drives the test:
        // no inputs, outputs are [array<qubit, ctrl_num>, qubit × target_num].
        let main_sig = Signature::new(
            type_row![],
            vec![array_type(ctrl_num, qb_t())]
                .into_iter()
                .chain(iter::repeat_n(qb_t(), target_num))
                .collect::<Vec<_>>(),
        );

        // Dagger modifier parameterised by the target qubit types.
        let dagger_op: ExtensionOp = {
            MODIFIER_EXTENSION
                .instantiate_extension_op(
                    &DAGGER_OP_ID,
                    [
                        iter::repeat_n(qb_t().into(), target_num)
                            .collect::<Vec<_>>()
                            .into(),
                        vec![].into(),
                    ],
                )
                .unwrap()
        };

        // Control modifier parameterised by c_num control qubits and the target qubit types.
        let control_op: ExtensionOp = {
            MODIFIER_EXTENSION
                .instantiate_extension_op(
                    &CONTROL_OP_ID,
                    [
                        Term::BoundedNat(ctrl_num),
                        iter::repeat_n(qb_t().into(), target_num)
                            .collect::<Vec<_>>()
                            .into(),
                        vec![].into(),
                    ],
                )
                .unwrap()
        };

        // Let the caller insert the function-under-test into the module.
        let foo = foo(&mut module, target_num);
        let foo_node = foo.node();

        // Build the "main" function body ---
        let main = {
            let mut func = module.define_function("main", main_sig).unwrap();

            // Load the function value; this is the wire that will be passed through modifiers.
            let mut call = func.load_func(&foo, &[]).unwrap();

            if dagger {
                // Wrap with Dagger before Control.
                call = func
                    .add_dataflow_op(dagger_op, vec![call])
                    .unwrap()
                    .out_wire(0);
            }

            // Wrap the (possibly daggered) function reference with the Control modifier.
            call = func
                .add_dataflow_op(control_op, vec![call])
                .unwrap()
                .out_wire(0);

            // Allocate ctrl_num fresh qubits to serve as control qubits.
            let mut controls = Vec::new();
            for _ in 0..ctrl_num {
                controls.push(
                    func.add_dataflow_op(TketOp::QAlloc, vec![])
                        .unwrap()
                        .out_wire(0),
                );
            }

            // Allocate target_num fresh qubits to serve as target qubits.
            let mut targ = Vec::new();
            for _ in 0..target_num {
                targ.push(
                    func.add_dataflow_op(TketOp::QAlloc, vec![])
                        .unwrap()
                        .out_wire(0),
                )
            }

            // Pack the control qubits into an array, then call the modified function
            // indirectly with [modified_fn, control_arr, targ...].
            let control_arr = func.add_new_array(qb_t(), controls).unwrap();
            let fn_outs = func
                .add_dataflow_op(
                    CallIndirect {
                        signature: call_sig,
                    },
                    [call, control_arr].into_iter().chain(targ),
                )
                .unwrap()
                .outputs();

            func.finish_with_outputs(fn_outs).unwrap()
        };

        // Set the function entrypoint and validate the fixture.
        let mut h = module.finish_hugr().unwrap();
        h.set_entrypoint(main.node());
        assert_matches!(h.validate(), Ok(()));
        (h, foo_node)
    }

    #[test]
    #[cfg_attr(miri, ignore = "bitvec 1.1.1 violates Miri Stacked Borrows checks.")]
    fn preserves_metadata() {
        use hugr_core::hugr::internal::HugrInternals;
        use serde_json::json;

        // Select corresponding nodes by their role, independently of their metadata.
        fn metadata_nodes(h: &Hugr, function: Node) -> [Node; 8] {
            let [input, output] = h.get_io(function).unwrap();
            let dfg = h
                .children(function)
                .find(|&n| matches!(h.get_optype(n), OpType::DFG(_)))
                .unwrap();
            let [dfg_input, dfg_output] = h.get_io(dfg).unwrap();
            let loader = h
                .children(h.entrypoint())
                .find(|&n| h.get_optype(n).is_load_function())
                .unwrap();
            let call = h
                .children(h.entrypoint())
                .find(|&n| h.get_optype(n).is_call_indirect())
                .unwrap();
            [
                function, input, output, dfg, dfg_input, dfg_output, loader, call,
            ]
        }

        let (mut h, identity) = modifier_test_hugr(
            1,
            1,
            |module, _| {
                let mut f = module
                    .define_function("identity", Signature::new_endo([qb_t()]))
                    .unwrap();
                let [q] = f.input_wires_arr();
                let body = f.dfg_builder_endo([(qb_t(), q)]).unwrap();
                let [q] = body.input_wires_arr();
                let body = body.finish_with_outputs([q]).unwrap();
                *f.finish_with_outputs(body.outputs()).unwrap().handle()
            },
            false,
        );
        let expected = metadata_nodes(&h, identity)
            .into_iter()
            .enumerate()
            .map(|(i, node)| {
                h.set_metadata_any(node, "test.id", json!(i));
                h.set_metadata_any(node, "test.payload", json!({"labels": ["a", "b"]}));
                h.node_metadata_map(node).clone()
            })
            .collect_vec();

        // These registrations must not be inherited by the generated function.
        h.set_metadata::<metadata::DaggeredImplementation>(identity, "unused_dagger".into());
        h.set_metadata::<metadata::ControlledImplementations>(identity, vec![]);
        h.set_metadata::<metadata::CtrlDaggeredImplementations>(identity, vec![]);

        // Adding a control invalidates the original one-qubit hint under either name.
        h.set_metadata::<metadata::ExpectedQubitsHint>(identity, 1);
        h.set_metadata_any(identity, "tket.hint.max_qubits", json!(1));

        test_resolve(&mut h);

        let identity =
            dfg_modify::find_module_func_by_name(&h, "__modified__identity[C1]").unwrap();
        for (node, metadata) in metadata_nodes(&h, identity).into_iter().zip(expected) {
            let actual = h.node_metadata_map(node);
            if matches!(h.get_optype(node), OpType::Input(_) | OpType::Output(_)) {
                assert!(
                    actual.is_empty(),
                    "rebuilt I/O node {node:?} retained metadata"
                );
            } else {
                assert_eq!(actual, &metadata);
            }
        }
    }

    #[test]
    /// Test that modifier passes under control preserve the order edges.
    #[cfg_attr(miri, ignore = "bitvec 1.1.1 violates Miri Stacked Borrows checks.")]
    fn control_modifier_preserves_state_order_edges() {
        fn state_order_edge_count(h: &Hugr, root: Node) -> usize {
            h.descendants(root)
                .flat_map(|node| {
                    h.node_outputs(node)
                        .filter(move |port| {
                            h.get_optype(node).port_kind(*port) == Some(EdgeKind::StateOrder)
                        })
                        .map(move |port| h.linked_inputs(node, port).count())
                })
                .sum()
        }

        fn foo(module: &mut ModuleBuilder<Hugr>, _: usize) -> FuncID<true> {
            let mut function = module
                .define_function(
                    "foo",
                    Signature::new_endo([qb_t(), qb_t(), qb_t(), qb_t(), qb_t()]),
                )
                .unwrap();
            function.set_unitary();
            let [x, z, control_1, control_2, target] = function.input_wires_arr();
            let x = function
                .add_dataflow_op(TketOp::X, [x])
                .unwrap()
                .out_wire(0);
            let z = function
                .add_dataflow_op(TketOp::Z, [z])
                .unwrap()
                .out_wire(0);
            let [control_1, control_2, target] = function
                .add_dataflow_op(TketOp::Toffoli, [control_1, control_2, target])
                .unwrap()
                .outputs_arr();
            *function
                .finish_with_outputs([x, z, control_1, control_2, target])
                .unwrap()
                .handle()
        }

        let (mut h, foo_node) = modifier_test_hugr(5, 3, foo, false);
        force_order(&mut h, foo_node, |_, _| 0).unwrap();
        assert_eq!(state_order_edge_count(&h, foo_node), 2);

        test_resolve(&mut h);
        let modified_function = h
            .nodes()
            .find(|node| {
                h.get_optype(*node)
                    .as_func_defn()
                    .is_some_and(|function| function.func_name().starts_with("__modified__"))
            })
            .unwrap();
        assert_eq!(state_order_edge_count(&h, modified_function), 16);
        assert_matches!(h.validate(), Ok(()));
    }

    #[test]
    /// Test that the signature_has_quantum_data method correctly identifies signatures with quantum data.
    /// Also test that signatures with quantum data in nested function types are not considered to have quantum data at the top level.
    fn signature_has_quantum_data_checks_boundary_types_only() {
        let resolver = ModifierResolver::<Node>::new();

        assert!(resolver.signature_has_quantum_data(&Signature::new_endo([qb_t()])));
        assert!(
            resolver
                .signature_has_quantum_data(&Signature::new([array_type(3, qb_t())], type_row![],))
        );
        assert!(
            resolver
                .signature_has_quantum_data(&Signature::new(type_row![], [array_type(3, qb_t())],))
        );

        let inner_quantum_function = Type::new_function(Signature::new_endo([qb_t()]));
        let outer_signature = Signature::new([inner_quantum_function], type_row![]);

        assert!(!resolver.signature_has_quantum_data(&outer_signature));

        let generic_ty = || Type::new_var_use(0, TypeBound::Linear);
        let generic_quantum_signature = Signature::new([generic_ty(), qb_t()], [generic_ty()]);
        assert!(resolver.signature_has_quantum_data(&generic_quantum_signature));

        let generic_classical_signature = Signature::new_endo([generic_ty()]);
        assert!(!resolver.signature_has_quantum_data(&generic_classical_signature));
    }

    #[test]
    /// Test that a LoadFunction node that is shared between a modifier and a direct call is not removed during resolution.
    #[cfg_attr(miri, ignore = "bitvec 1.1.1 violates Miri Stacked Borrows checks.")]
    fn shared_loaded_function_is_not_removed() {
        let mut module = ModuleBuilder::new();

        let foo_sig = Signature::new_endo(vec![qb_t()]);
        let foo = {
            let mut func = module.define_function("foo", foo_sig.clone()).unwrap();
            func.set_unitary();
            let mut inputs: Vec<Wire> = func.input_wires().collect();
            inputs[0] = func
                .add_dataflow_op(TketOp::X, vec![inputs[0]])
                .unwrap()
                .out_wire(0);
            func.finish_with_outputs(inputs).unwrap()
        };
        let foo_node = foo.node();

        let ctrl_num = 1;
        let controlled_sig = Signature::new_endo(vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let main_sig = Signature::new(
            type_row![],
            vec![array_type(ctrl_num, qb_t()), qb_t(), qb_t()],
        );
        let control_op: ExtensionOp = MODIFIER_EXTENSION
            .instantiate_extension_op(
                &CONTROL_OP_ID,
                [
                    Term::BoundedNat(ctrl_num),
                    vec![qb_t().into()].into(),
                    vec![].into(),
                ],
            )
            .unwrap();

        let (main, shared_load_node) = {
            let mut func = module.define_function("main", main_sig).unwrap();
            let loaded = func.load_func(foo.handle(), &[]).unwrap();
            let shared_load_node = loaded.node();

            let modified_fn = func
                .add_dataflow_op(control_op, vec![loaded])
                .unwrap()
                .out_wire(0);

            let control = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let controlled_target = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let direct_target = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let control_arr = func.add_new_array(qb_t(), [control]).unwrap();

            let [control_arr, controlled_target] = func
                .add_dataflow_op(
                    CallIndirect {
                        signature: controlled_sig,
                    },
                    [modified_fn, control_arr, controlled_target],
                )
                .unwrap()
                .outputs_arr();

            let direct_target = func
                .add_dataflow_op(CallIndirect { signature: foo_sig }, [loaded, direct_target])
                .unwrap()
                .out_wire(0);

            let main = func
                .finish_with_outputs([control_arr, controlled_target, direct_target])
                .unwrap();
            (main, shared_load_node)
        };

        let mut h = module.finish_hugr().unwrap();
        h.set_entrypoint(main.node());
        assert_matches!(h.validate(), Ok(()));

        test_resolve(&mut h);

        // Check that the shared load and original function are still present after resolution.
        assert!(h.contains_node(shared_load_node));
        assert!(h.contains_node(foo_node));
        assert_matches!(h.validate(), Ok(()));
    }

    #[test]
    /// Test that an unmodified function that is not used by any remaining modifier is preserved after resolution.
    fn unused_unmodified_function_is_preserved() {
        let mut module = ModuleBuilder::new();

        // `foo` is loaded through a modifier in `main`, so resolving the modifier
        // should create a replacement function and leave the original `foo` unused.
        let foo_sig = Signature::new_endo(vec![qb_t()]);
        let foo = {
            let mut func = module.define_function("foo", foo_sig.clone()).unwrap();
            func.set_unitary();
            let mut inputs: Vec<Wire> = func.input_wires().collect();
            inputs[0] = func
                .add_dataflow_op(TketOp::X, vec![inputs[0]])
                .unwrap()
                .out_wire(0);
            func.finish_with_outputs(inputs).unwrap()
        };
        let foo_node = foo.node();

        // This function is unused before and after resolution, but it was not
        // modified by the resolver and so must be preserved by this cleanup.
        let unused = {
            let func = module
                .define_function("unused", Signature::new_endo(vec![qb_t()]))
                .unwrap();
            let inputs = func.input_wires();
            func.finish_with_outputs(inputs).unwrap()
        };
        let unused_node = unused.node();

        let ctrl_num = 1;
        let controlled_sig = Signature::new_endo(vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let main_sig = Signature::new(type_row![], vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let control_op: ExtensionOp = MODIFIER_EXTENSION
            .instantiate_extension_op(
                &CONTROL_OP_ID,
                [
                    Term::BoundedNat(ctrl_num),
                    vec![qb_t().into()].into(),
                    vec![].into(),
                ],
            )
            .unwrap();

        let main = {
            let mut func = module.define_function("main", main_sig).unwrap();
            // Build `LoadFunction(foo) -> Control -> CallIndirect`.
            let loaded = func.load_func(foo.handle(), &[]).unwrap();
            let modified_fn = func
                .add_dataflow_op(control_op, vec![loaded])
                .unwrap()
                .out_wire(0);
            let control = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let target = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let control_arr = func.add_new_array(qb_t(), [control]).unwrap();
            let outputs = func
                .add_dataflow_op(
                    CallIndirect {
                        signature: controlled_sig,
                    },
                    [modified_fn, control_arr, target],
                )
                .unwrap()
                .outputs();
            func.finish_with_outputs(outputs).unwrap()
        };

        let mut h = module.finish_hugr().unwrap();
        h.set_entrypoint(main.node());
        assert_matches!(h.validate(), Ok(()));

        test_resolve(&mut h);

        // Only the original function that was actually replaced is removed.
        assert!(!h.contains_node(foo_node));
        assert!(h.contains_node(unused_node));
        assert_matches!(h.validate(), Ok(()));
    }

    #[test]
    /// Test that a public function used through a modifier is preserved after resolution.
    fn modified_public_function_is_not_removed_after_passes() {
        let mut module = ModuleBuilder::new();

        let foo_sig = Signature::new_endo(vec![qb_t()]);
        let foo = {
            let mut func = module
                .define_function_vis("foo", foo_sig, Visibility::Public)
                .unwrap();

            func.set_unitary();
            let mut inputs: Vec<Wire> = func.input_wires().collect();
            inputs[0] = func
                .add_dataflow_op(TketOp::X, vec![inputs[0]])
                .unwrap()
                .out_wire(0);
            func.finish_with_outputs(inputs).unwrap()
        };
        let foo_node = foo.node();

        let ctrl_num = 1;
        let controlled_sig = Signature::new_endo(vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let main_sig = Signature::new(type_row![], vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let control_op: ExtensionOp = MODIFIER_EXTENSION
            .instantiate_extension_op(
                &CONTROL_OP_ID,
                [
                    Term::BoundedNat(ctrl_num),
                    vec![qb_t().into()].into(),
                    vec![].into(),
                ],
            )
            .unwrap();

        let main = {
            let mut func = module.define_function("main", main_sig).unwrap();
            let loaded = func.load_func(foo.handle(), &[]).unwrap();
            let modified_fn = func
                .add_dataflow_op(control_op, vec![loaded])
                .unwrap()
                .out_wire(0);
            let control = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let target = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let control_arr = func.add_new_array(qb_t(), [control]).unwrap();
            let outputs = func
                .add_dataflow_op(
                    CallIndirect {
                        signature: controlled_sig,
                    },
                    [modified_fn, control_arr, target],
                )
                .unwrap()
                .outputs();
            func.finish_with_outputs(outputs).unwrap()
        };

        let mut h = module.finish_hugr().unwrap();
        h.set_entrypoint(main.node());
        assert_matches!(h.validate(), Ok(()));

        test_resolve(&mut h);

        assert!(h.contains_node(foo_node));
        assert_matches!(h.validate(), Ok(()));
    }

    #[rstest::rstest]
    #[case::entrypoint(Preserve::Entrypoint)]
    #[case::public(Preserve::Public)]
    fn global_scope_resolves_nested_entrypoint(#[case] preserve: Preserve) {
        let mut module = ModuleBuilder::new();
        let signature = Signature::new_endo([qb_t()]);
        let leaf = {
            let function = module.define_function("leaf", signature.clone()).unwrap();
            let inputs = function.input_wires();
            function.finish_with_outputs(inputs).unwrap()
        };
        let mut main = module.define_function("main", signature.clone()).unwrap();
        let mut nested = main
            .dfg_builder(signature.clone(), main.input_wires())
            .unwrap();
        let [q] = nested.input_wires_arr();
        let loaded = nested.load_func(leaf.handle(), &[]).unwrap();
        let dagger = MODIFIER_EXTENSION
            .instantiate_extension_op(
                &DAGGER_OP_ID,
                [Term::new_list([qb_t()]), Term::new_list(Vec::<Type>::new())],
            )
            .unwrap();
        let modified = nested
            .add_dataflow_op(dagger, [loaded])
            .unwrap()
            .out_wire(0);
        let call = nested
            .add_dataflow_op(CallIndirect { signature }, [modified, q])
            .unwrap();
        let nested = nested.finish_with_outputs(call.outputs()).unwrap();
        let entrypoint = nested.node();
        let main = main.finish_with_outputs(nested.outputs()).unwrap();
        let mut h = module.finish_hugr().unwrap();
        h.set_entrypoint(entrypoint);

        test_resolve_with_scope(&mut h, PassScope::Global(preserve));
        assert_eq!(h.entrypoint(), entrypoint);
        assert!(h.contains_node(main.node()));
    }

    #[test]
    /// Test that public modified functions may be removed when the scope permits it.
    fn modified_public_function_is_removed_when_not_preserved_by_scope() {
        let mut module = ModuleBuilder::new();

        let foo_sig = Signature::new_endo(vec![qb_t()]);
        let foo = {
            let mut func = module
                .define_function_vis("foo", foo_sig, Visibility::Public)
                .unwrap();
            func.set_unitary();
            let mut inputs: Vec<Wire> = func.input_wires().collect();
            inputs[0] = func
                .add_dataflow_op(TketOp::X, vec![inputs[0]])
                .unwrap()
                .out_wire(0);
            func.finish_with_outputs(inputs).unwrap()
        };
        let foo_node = foo.node();

        let ctrl_num = 1;
        let controlled_sig = Signature::new_endo(vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let main_sig = Signature::new(type_row![], vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let control_op: ExtensionOp = MODIFIER_EXTENSION
            .instantiate_extension_op(
                &CONTROL_OP_ID,
                [
                    Term::BoundedNat(ctrl_num),
                    vec![qb_t().into()].into(),
                    vec![].into(),
                ],
            )
            .unwrap();

        let main_node = {
            let mut func = module.define_function("main", main_sig).unwrap();
            let loaded = func.load_func(foo.handle(), &[]).unwrap();
            let modified_fn = func
                .add_dataflow_op(control_op, vec![loaded])
                .unwrap()
                .out_wire(0);
            let control = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let target = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let control_arr = func.add_new_array(qb_t(), [control]).unwrap();
            let outputs = func
                .add_dataflow_op(
                    CallIndirect {
                        signature: controlled_sig,
                    },
                    [modified_fn, control_arr, target],
                )
                .unwrap()
                .outputs();
            func.finish_with_outputs(outputs).unwrap().node()
        };

        let mut h = module.finish_hugr().unwrap();
        h.set_entrypoint(main_node);
        assert_matches!(h.validate(), Ok(()));

        let scope = PassScope::Global(Preserve::Entrypoint);
        test_resolve_with_scope(&mut h, scope);

        assert!(!h.contains_node(foo_node));
        assert_matches!(h.validate(), Ok(()));
    }

    #[test]
    /// Test that a still used function is not removed
    #[cfg_attr(miri, ignore = "bitvec 1.1.1 violates Miri Stacked Borrows checks.")]
    fn modified_dependency_is_preserved_when_original_caller_is_live() {
        let mut module = ModuleBuilder::new();

        // `foo` is a dependency of `bar`. Resolving the modified call to `bar`
        // also creates a modified copy of `foo` for the replacement `bar`.
        let foo_sig = Signature::new_endo(vec![qb_t()]);
        let foo = {
            let mut func = module.define_function("foo", foo_sig.clone()).unwrap();
            func.set_unitary();
            let mut inputs: Vec<Wire> = func.input_wires().collect();
            inputs[0] = func
                .add_dataflow_op(TketOp::X, vec![inputs[0]])
                .unwrap()
                .out_wire(0);
            func.finish_with_outputs(inputs).unwrap()
        };
        let foo_node = foo.node();

        // `bar` is used both through a modifier and by a plain direct call in
        // `main`, so the original `bar` must remain live after resolution.
        let bar = {
            let mut func = module.define_function("bar", foo_sig.clone()).unwrap();
            func.set_unitary();
            let call = func.call(foo.handle(), &[], func.input_wires()).unwrap();
            func.finish_with_outputs(call.outputs()).unwrap()
        };
        let bar_node = bar.node();

        let ctrl_num = 1;
        let controlled_sig = Signature::new_endo(vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let main_sig = Signature::new(
            type_row![],
            vec![array_type(ctrl_num, qb_t()), qb_t(), qb_t()],
        );
        let control_op: ExtensionOp = MODIFIER_EXTENSION
            .instantiate_extension_op(
                &CONTROL_OP_ID,
                [
                    Term::BoundedNat(ctrl_num),
                    vec![qb_t().into()].into(),
                    vec![].into(),
                ],
            )
            .unwrap();

        let main = {
            let mut func = module.define_function("main", main_sig).unwrap();
            // One branch uses a controlled indirect call to `bar`; the other
            // branch calls the original `bar` directly.
            let loaded = func.load_func(bar.handle(), &[]).unwrap();
            let modified_fn = func
                .add_dataflow_op(control_op, vec![loaded])
                .unwrap()
                .out_wire(0);

            let control = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let controlled_target = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let direct_target = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let control_arr = func.add_new_array(qb_t(), [control]).unwrap();

            let [control_arr, controlled_target] = func
                .add_dataflow_op(
                    CallIndirect {
                        signature: controlled_sig,
                    },
                    [modified_fn, control_arr, controlled_target],
                )
                .unwrap()
                .outputs_arr();
            let direct_target = func
                .call(bar.handle(), &[], [direct_target])
                .unwrap()
                .out_wire(0);

            func.finish_with_outputs([control_arr, controlled_target, direct_target])
                .unwrap()
        };

        let mut h = module.finish_hugr().unwrap();
        h.set_entrypoint(main.node());
        assert_matches!(h.validate(), Ok(()));

        test_resolve(&mut h);

        // Keeping original `bar` also requires keeping its original dependency `foo`.
        assert!(h.contains_node(bar_node));
        assert!(h.contains_node(foo_node));
        assert_matches!(h.validate(), Ok(()));
    }

    fn load_guppy_example(file: impl AsRef<Path>) -> std::io::Result<Hugr> {
        let reader = fs::File::open(file)?;
        let reader = BufReader::new(reader);
        Ok(Hugr::load(reader, None).unwrap())
    }

    /// Assert that every modifier has been resolved, including in retained functions.
    pub(crate) fn assert_modifiers_resolved(h: &impl HugrView<Node = Node>) {
        let unresolved = h
            .nodes()
            .filter_map(|node| {
                Modifier::from_optype(h.get_optype(node)).map(|modifier| (node, modifier))
            })
            .collect_vec();
        assert!(
            unresolved.is_empty(),
            "Unresolved modifier nodes: {unresolved:?}"
        );
    }

    /// Run the modifier pass with its default scope, then validate and check every node.
    pub(crate) fn test_resolve(h: &mut Hugr) {
        test_resolve_with_scope(h, PassScope::default());
    }

    fn test_resolve_with_scope(h: &mut Hugr, scope: PassScope) {
        assert_matches!(h.validate(), Ok(()));
        ModifierResolverPass::default()
            .with_scope(scope)
            .run(h)
            .unwrap();
        assert_modifiers_resolved(h);
        assert_matches!(h.validate(), Ok(()));
    }

    /// Run the pass on hugrs generated by guppy and modifier examples.
    #[rstest::rstest]
    #[case::cfg_in_ctrl("../../test_files/modifier_examples/cfg_in_ctrl.hugr")]
    #[case::classical_function("../../test_files/modifier_examples/classical_function.hugr")]
    #[case::complex_cfg_higher_order(
        "../../test_files/modifier_examples/complex_cfg_higher_order.hugr"
    )]
    #[case::double_modifier("../../test_files/modifier_examples/double_modifier.hugr")]
    #[case::even_dagger("../../test_files/modifier_examples/even_dagger.hugr")]
    #[case::higher_order_recursive(
        "../../test_files/modifier_examples/higher_order_recursive.hugr"
    )]
    #[case::loaded_pytket("../../test_files/modifier_examples/loaded_pytket.hugr")]
    #[case::multiple_functions("../../test_files/modifier_examples/multiple_functions.hugr")]
    #[case::nested_multiple("../../test_files/modifier_examples/nested_multiple.hugr")]
    #[case::simple_higher_order("../../test_files/modifier_examples/simple_higher_order.hugr")]
    #[case::subscript_in_dagger_ctrl(
        "../../test_files/modifier_examples/subscript_in_dagger_ctrl.hugr"
    )]
    #[case::struct_in_dagger_ctrl("../../test_files/modifier_examples/struct_in_dagger_ctrl.hugr")]
    #[case::custom_modifier1("../../test_files/modifier_examples/custom_modifier.hugr")]
    #[case::multiple_fun_call("../../test_files/modifier_examples/multiple_fun_call.hugr")]
    #[case::power_modifier("../../test_files/modifier_examples/power_modifier.hugr")]
    #[cfg_attr(miri, ignore)] // Opening files is not supported in (isolated) miri
    fn test_examples(#[case] example: &str) {
        let mut h = load_guppy_example(example).unwrap();
        test_resolve(&mut h);
    }

    #[test]
    #[cfg_attr(miri, ignore)] // Opening files is not supported in (isolated) miri
    fn custom_dagger_preserves_empty_control_array() {
        let mut h = load_guppy_example(
            "../../test_files/modifier_examples/regressions/empty_control_custom_dagger.hugr",
        )
        .unwrap();
        test_resolve(&mut h);

        let signature = Signature::new_endo([array_type(0, qb_t()), qb_t()]);
        let adapter = h
            .children(h.module_root())
            .find(|&node| {
                h.get_optype(node)
                    .as_func_defn()
                    .is_some_and(|defn| defn.signature().body() == &signature)
                    && h.children(node).any(|child| h.get_optype(child).is_call())
            })
            .unwrap();
        let callee = h
            .children(adapter)
            .find_map(|node| {
                h.get_optype(node)
                    .is_call()
                    .then(|| h.static_source(node).unwrap())
            })
            .unwrap();
        assert!(
            h.get_optype(callee)
                .as_func_defn()
                .unwrap()
                .func_name()
                .ends_with(".phase.daggered")
        );
    }

    #[test]
    #[cfg_attr(miri, ignore)] // Opening files is not supported in (isolated) miri
    fn power_resolution_marks_generated_tail_loops() {
        let mut h =
            load_guppy_example("../../test_files/modifier_examples/power_modifier.hugr").unwrap();
        test_resolve(&mut h);

        // The example also contains ordinary Guppy loops (e.g. array
        // construction). Check the outer loops of powered wrappers only.
        let powered_functions = h
            .children(h.module_root())
            .filter(|&node| {
                h.get_optype(node).as_func_defn().is_some_and(|defn| {
                    defn.func_name()
                        .rsplit_once('[')
                        .is_some_and(|(_, modifiers)| modifiers.contains('P'))
                })
            })
            .collect_vec();
        assert!(!powered_functions.is_empty());
        for function in powered_functions {
            let conditional = h
                .children(function)
                .find(|&node| matches!(h.get_optype(node), OpType::Conditional(_)))
                .unwrap();
            let positive_case = h.children(conditional).nth(1).unwrap();
            let tail_loop = h
                .children(positive_case)
                .find(|&node| matches!(h.get_optype(node), OpType::TailLoop(_)))
                .unwrap();
            assert_eq!(h.get_metadata::<IsPowerLoop>(tail_loop), Some(true));
        }
    }

    #[test]
    /// Test that a function containing an unknown extension op returns an
    /// [`ModifierResolverErrors::UnResolvable`] error.
    fn unknown_extension_op_in_modified_function_returns_error() {
        use hugr::extension::{ExtensionId, Version};
        use hugr_core::Extension;
        use std::sync::Arc;

        // Build a minimal custom extension.
        let unknown_ext: Arc<Extension> = Extension::new_arc(
            ExtensionId::new_unchecked("test.unknown_ext"),
            Version::new(0, 0, 1),
            |ext, ext_ref| {
                ext.add_op(
                    "UnknownQubitOp".into(),
                    String::new(),
                    Signature::new_endo(vec![qb_t()]),
                    ext_ref,
                )
                .unwrap();
            },
        );
        let unknown_op = unknown_ext
            .instantiate_extension_op("UnknownQubitOp", [])
            .unwrap();

        let mut module = ModuleBuilder::new();

        let foo = {
            let mut func = module
                .define_function("foo", Signature::new_endo(vec![qb_t()]))
                .unwrap();
            let inputs: Vec<Wire> = func.input_wires().collect();
            let qubit = func
                .add_dataflow_op(unknown_op, inputs)
                .unwrap()
                .out_wire(0);
            func.finish_with_outputs([qubit]).unwrap()
        };

        let ctrl_num = 1u64;
        let controlled_sig = Signature::new_endo(vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let main_sig = Signature::new(type_row![], vec![array_type(ctrl_num, qb_t()), qb_t()]);
        let control_op: ExtensionOp = MODIFIER_EXTENSION
            .instantiate_extension_op(
                &CONTROL_OP_ID,
                [
                    Term::BoundedNat(ctrl_num),
                    vec![qb_t().into()].into(),
                    vec![].into(),
                ],
            )
            .unwrap();

        let main = {
            let mut func = module.define_function("main", main_sig).unwrap();
            let loaded = func.load_func(foo.handle(), &[]).unwrap();
            let modified_fn = func
                .add_dataflow_op(control_op, vec![loaded])
                .unwrap()
                .out_wire(0);
            let control = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let target = func
                .add_dataflow_op(TketOp::QAlloc, vec![])
                .unwrap()
                .out_wire(0);
            let control_arr = func.add_new_array(qb_t(), [control]).unwrap();
            let outputs = func
                .add_dataflow_op(
                    CallIndirect {
                        signature: controlled_sig,
                    },
                    [modified_fn, control_arr, target],
                )
                .unwrap()
                .outputs();
            func.finish_with_outputs(outputs).unwrap()
        };

        let mut h = module.finish_hugr().unwrap();
        h.set_entrypoint(main.node());
        assert_matches!(h.validate(), Ok(()));

        let result = resolve_modifier(&mut h, &PassScope::default());
        assert_matches!(
            result,
            Err(ModifierResolverErrors::UnResolvable { node: _, msg, optype: _ }) => {
                assert_eq!(msg, "unknown quantum operation.");
            }
        );
    }
}
