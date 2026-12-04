use super::handlers::register_cell_ownership;
use super::{LinearizeError, NodeTemplate, ReplaceTypes, ReplaceTypesError, ReplacementOptions};
use crate::extension::cell::{CellOp, CellOpBuilder, CellOpDef, cell_type};
use crate::passes::ComposablePass;
use hugr_core::builder::{
    BuildError, DFGBuilder, Dataflow, DataflowHugr, DataflowSubContainer, FunctionBuilder,
    HugrBuilder, ModuleBuilder, inout_sig,
};
use hugr_core::extension::prelude::{bool_t, qb_t, usize_t};
use hugr_core::hugr::hugrmut::HugrMut;
use hugr_core::hugr::linking::{NameLinkingPolicy, OnMultiDefn};
use hugr_core::ops::handle::NodeHandle;
use hugr_core::std_extensions::collections::{array::array_type, borrow_array::borrow_array_type};
use hugr_core::types::{Signature, Type};
use hugr_core::{Hugr, HugrView, Node, Visibility};
use itertools::Itertools;
use rstest::rstest;

fn read_signature(payload: Type) -> Signature {
    let cell = cell_type(payload.clone());
    inout_sig([cell.clone()], [cell, payload])
}

fn read_cell_graph(payload: Type) -> Hugr {
    let mut builder = DFGBuilder::new(read_signature(payload.clone())).unwrap();
    let [cell] = builder.input_wires_arr();
    let (cell, value) = builder.add_read_cell(cell, payload).unwrap();
    builder.finish_hugr_with_outputs([cell, value]).unwrap()
}

fn map_callback(graph: &Hugr, payload: Type) -> Node {
    let map = CellOp::map(payload.clone(), [], [payload]);
    let node = graph
        .nodes()
        .find(|&n| graph.get_optype(n).cast::<CellOp>().as_ref() == Some(&map))
        .unwrap();
    let (load, _) = graph.single_linked_output(node, 1).unwrap();
    graph.static_source(load).unwrap()
}

#[test]
fn cell_read_preserves_linked_copy_function() {
    fn external(name: &str, payload: Type, outputs: Vec<Type>) -> NodeTemplate {
        let mut mb = ModuleBuilder::new();
        let func = mb
            .declare(name, inout_sig([payload], outputs).into())
            .unwrap();
        let mut graph = mb.finish_hugr().unwrap();
        graph.set_entrypoint(func.node());
        NodeTemplate::call_to_function(graph, &[]).unwrap()
    }
    let mut graph = read_cell_graph(usize_t());
    let mut pass = ReplaceTypes::default();
    register_cell_ownership(&mut pass);
    let payload = cell_type(bool_t());
    pass.set_replace_type(usize_t().as_extension().unwrap().clone(), payload.clone());
    pass.linearizer_mut()
        .register_simple(
            payload.as_extension().unwrap().clone(),
            external(
                "retain_owner",
                payload.clone(),
                vec![payload.clone(), payload.clone()],
            ),
            external("release_owner", payload, vec![]),
        )
        .unwrap();
    pass.run(&mut graph).unwrap();
    graph.validate().unwrap();
    let callback = map_callback(&graph, cell_type(bool_t()));
    let call = graph
        .descendants(callback)
        .find(|&n| graph.get_optype(n).is_call())
        .unwrap();
    let retain = graph.static_source(call).unwrap();
    assert_eq!(
        graph.get_optype(retain).as_func_decl().unwrap().func_name(),
        "retain_owner"
    );
}

#[rstest]
#[case(NameLinkingPolicy::default(), false)]
#[case(NameLinkingPolicy::default().on_multiple_defn(OnMultiDefn::UseSource), true)]
fn cell_write_respects_discard_link_policy(
    #[case] policy: NameLinkingPolicy,
    #[case] use_source: bool,
) {
    let payload = cell_type(bool_t());
    let cleanup_sig = inout_sig([payload.clone()], []);
    let mut callee =
        FunctionBuilder::new_vis("cleanup", cleanup_sig.clone(), Visibility::Public).unwrap();
    let [arg] = callee.input_wires_arr();
    let (first, second) = callee.add_dup_cell(arg, bool_t()).unwrap();
    callee.add_free_cell(first, bool_t()).unwrap();
    callee.add_free_cell(second, bool_t()).unwrap();
    let replacement =
        NodeTemplate::call_to_function(callee.finish_hugr_with_outputs([]).unwrap(), &[]).unwrap();
    let NodeTemplate::LinkedHugr(graph, _) = replacement else {
        unreachable!()
    };
    let discard = NodeTemplate::LinkedHugr(graph, policy);

    let mut b = DFGBuilder::new(inout_sig(
        [cell_type(usize_t()), usize_t()],
        [cell_type(usize_t())],
    ))
    .unwrap();
    let mut m = b.module_root_builder();
    let mut clash = m
        .define_function_vis("cleanup", cleanup_sig, Visibility::Public)
        .unwrap();
    let [arg] = clash.input_wires_arr();
    clash.add_free_cell(arg, bool_t()).unwrap();
    clash.finish_with_outputs([]).unwrap();
    let [handle, value] = b.input_wires_arr();
    let handle = b.add_write_cell(handle, value).unwrap();
    let mut graph = b.finish_hugr_with_outputs([handle]).unwrap();
    graph.validate().unwrap();
    let mut pass = ReplaceTypes::default();
    register_cell_ownership(&mut pass);
    pass.set_replace_type(usize_t().as_extension().unwrap().clone(), payload.clone());
    pass.linearizer_mut()
        .register_simple(
            payload.as_extension().unwrap().clone(),
            NodeTemplate::SingleOp(CellOpDef::Dup.with_type(bool_t()).into()),
            discard,
        )
        .unwrap();
    let result = pass.run(&mut graph);
    if use_source {
        result.unwrap();
        graph.validate().unwrap();
        let call = graph
            .nodes()
            .find(|&n| graph.get_optype(n).is_call())
            .unwrap();
        let cleanup = graph.static_source(call).unwrap();
        assert!(graph.descendants(cleanup).any(|n| {
            graph
                .get_optype(n)
                .as_extension_op()
                .is_some_and(|op| op.qualified_id() == "tket.cell.Dup")
        }));
    } else {
        let Err(ReplaceTypesError::AddTemplateError(_, error)) = result else {
            panic!("expected a linking error for the conflicting discard function");
        };
        assert!(matches!(*error, BuildError::HugrLinkingError(
            hugr_core::hugr::linking::NameLinkingError::MultipleDefn(ref name, ..)
        ) if name == "cleanup"));
    }
}

#[test]
fn existing_cell_payload_and_dup_follow_composed_linear_replacements() {
    let temp = cell_type(bool_t());
    let mut b = DFGBuilder::new(inout_sig(
        [cell_type(qb_t())],
        [cell_type(qb_t()), cell_type(qb_t())],
    ))
    .unwrap();
    let [p] = b.input_wires_arr();
    let (a, b_out) = b.add_dup_cell(p, qb_t()).unwrap();
    let mut graph = b.finish_hugr_with_outputs([a, b_out]).unwrap();
    let mut first = ReplaceTypes::default();
    first.set_replace_type(qb_t().as_extension().unwrap().clone(), temp.clone());
    first.run(&mut graph).unwrap();
    graph.validate().unwrap();
    let target = array_type(2, qb_t());
    let mut second = ReplaceTypes::default();
    second.set_replace_type(temp.as_extension().unwrap().clone(), target.clone());
    second.run(&mut graph).unwrap();
    graph.validate().unwrap();
    assert_eq!(
        graph.signature(graph.entrypoint()).unwrap().into_owned(),
        Signature::new(
            [cell_type(target.clone())],
            [cell_type(target.clone()), cell_type(target.clone())]
        )
    );
    let dup = graph
        .nodes()
        .find_map(|n| {
            graph
                .get_optype(n)
                .as_extension_op()
                .filter(|op| op.qualified_id() == "tket.cell.Dup")
        })
        .unwrap();
    assert_eq!(dup.args(), [target.into()]);
}

#[rstest]
#[case(0, bool_t())]
#[case(1, qb_t())]
#[case(2, qb_t())]
#[case(4, qb_t())]
fn replace_value_with_shared_cell(#[case] uses: usize, #[case] payload: Type) {
    let builder = DFGBuilder::new(inout_sig([usize_t()], vec![usize_t(); uses])).unwrap();
    let [value] = builder.input_wires_arr();
    let mut graph = builder.finish_hugr_with_outputs(vec![value; uses]).unwrap();
    let mut pass = ReplaceTypes::default();
    let cell = cell_type(payload);
    pass.set_replace_type(usize_t().as_extension().unwrap().clone(), cell.clone());
    register_cell_ownership(&mut pass);
    pass.run(&mut graph).unwrap();
    graph.validate().unwrap();
    assert_eq!(
        graph.signature(graph.entrypoint()).unwrap().as_ref(),
        &inout_sig([cell.clone()], vec![cell; uses])
    );
    let ops = graph
        .nodes()
        .filter_map(|n| graph.get_optype(n).as_extension_op())
        .map(|op| op.qualified_id().to_string())
        .collect_vec();
    if uses == 0 {
        assert_eq!(ops, ["tket.cell.Free"]);
    } else {
        assert_eq!(ops, vec!["tket.cell.Dup"; uses - 1]);
    }
}

#[test]
fn unused_cell_releases_its_linear_payload() {
    let builder = DFGBuilder::new(inout_sig([usize_t()], [])).unwrap();
    let graph = builder.finish_hugr_with_outputs([]).unwrap();
    let mut pass = ReplaceTypes::default();
    register_cell_ownership(&mut pass);
    let mut missing_rule = graph.clone();
    pass.set_replace_type(usize_t().as_extension().unwrap().clone(), cell_type(qb_t()));
    assert_eq!(
        pass.run(&mut missing_rule),
        Err(ReplaceTypesError::LinearizeError(
            LinearizeError::NeedCopyDiscard(Box::new(qb_t()))
        ))
    );

    // Discarding an array of handles requires a module-level scan function
    // reachable through the Some branch of the outer cell's release.
    let mut graph = graph;
    pass.set_replace_type(
        usize_t().as_extension().unwrap().clone(),
        cell_type(array_type(2, cell_type(bool_t()))),
    );
    pass.run(&mut graph).unwrap();
    graph.validate().unwrap();
    assert_eq!(
        graph
            .nodes()
            .filter_map(|n| graph.get_optype(n).as_extension_op())
            .filter(|op| op.qualified_id() == "tket.cell.Free")
            .count(),
        2
    );
}

#[test]
fn cell_write_discards_at_the_final_replacement_type() {
    let signature = |ty: Type| inout_sig([cell_type(ty.clone()), ty.clone()], [cell_type(ty)]);
    let mut builder = DFGBuilder::new(signature(usize_t())).unwrap();
    let [cell, new] = builder.input_wires_arr();
    let cell = builder.add_write_cell(cell, new).unwrap();
    let mut graph = builder.finish_hugr_with_outputs([cell]).unwrap();
    let mut pass = ReplaceTypes::default();
    register_cell_ownership(&mut pass);
    let target = cell_type(usize_t());
    pass.set_replace_type_with_options(
        usize_t().as_extension().unwrap().clone(),
        target.clone(),
        ReplacementOptions::default(),
    );
    pass.run(&mut graph).unwrap();
    graph.validate().unwrap();
    assert_eq!(
        graph.signature(graph.entrypoint()).unwrap().as_ref(),
        &signature(target)
    );
    let ops = graph
        .nodes()
        .filter_map(|n| graph.get_optype(n).as_extension_op())
        .map(|op| op.qualified_id().to_string())
        .sorted()
        .collect_vec();
    assert_eq!(ops, ["tket.cell.Free", "tket.cell.Swap"]);
}

#[test]
fn cell_and_ptr_reads_keep_their_signatures_for_copyable_replacements() {
    use hugr_core::std_extensions::ptr::{PtrOpBuilder, ptr_type};

    let signature = |ty: Type| {
        inout_sig(
            [cell_type(ty.clone()), ptr_type(ty.clone())],
            [cell_type(ty.clone()), ty.clone(), ty],
        )
    };
    let mut builder = DFGBuilder::new(signature(usize_t())).unwrap();
    let [cell, ptr] = builder.input_wires_arr();
    let (cell, cell_value) = builder.add_read_cell(cell, usize_t()).unwrap();
    let ptr_value = builder.add_read_ptr(ptr, usize_t()).unwrap();
    let mut graph = builder
        .finish_hugr_with_outputs([cell, cell_value, ptr_value])
        .unwrap();

    let mut pass = ReplaceTypes::default();
    pass.set_replace_type(usize_t().as_extension().unwrap().clone(), bool_t());
    pass.run(&mut graph).unwrap();
    graph.validate().unwrap();
    assert_eq!(
        graph.signature(graph.entrypoint()).unwrap().as_ref(),
        &signature(bool_t())
    );
    let ops = graph
        .nodes()
        .filter_map(|n| graph.get_optype(n).as_extension_op())
        .map(|op| op.qualified_id().to_string())
        .sorted()
        .collect_vec();
    assert_eq!(ops, ["ptr.Read", "tket.cell.Read"]);
}

#[test]
fn cell_read_duplicates_the_inner_handle_at_the_final_payload_type() {
    let mut graph = read_cell_graph(usize_t());
    let mut pass = ReplaceTypes::new_empty();
    register_cell_ownership(&mut pass);
    // The new handle still contains the source type. Rewriting the callback
    // a second time would introduce an extra layer of Cell.
    let inner = cell_type(usize_t());
    pass.set_replace_type_with_options(
        usize_t().as_extension().unwrap().clone(),
        inner.clone(),
        ReplacementOptions::default(),
    );
    pass.run(&mut graph).unwrap();
    graph.validate().unwrap();
    assert_eq!(
        graph.signature(graph.entrypoint()).unwrap().as_ref(),
        &read_signature(inner.clone())
    );

    let callback = map_callback(&graph, inner);
    let copies = graph
        .descendants(callback)
        .filter_map(|n| graph.get_optype(n).cast::<CellOp>())
        .collect_vec();
    assert_eq!(copies, [CellOpDef::Dup.with_type(usize_t())]);
}

#[rstest]
#[case::two_array_types(borrow_array_type(2, cell_type(bool_t())))]
#[case::nested_tuple(Type::new_tuple([cell_type(bool_t())]))]
fn repeated_cell_reads_link_array_copy_helpers(#[case] other: Type) {
    let ty = usize_t();
    let cell = cell_type(ty.clone());
    let mut builder =
        DFGBuilder::new(inout_sig([cell.clone()], [cell, ty.clone(), ty.clone()])).unwrap();
    let [handle] = builder.input_wires_arr();
    let (handle, first) = builder.add_read_cell(handle, ty.clone()).unwrap();
    let (handle, second) = builder.add_read_cell(handle, ty).unwrap();
    let mut graph = builder
        .finish_hugr_with_outputs([handle, first, second])
        .unwrap();
    let mut pass = ReplaceTypes::default();
    register_cell_ownership(&mut pass);
    pass.set_replace_type(
        usize_t().as_extension().unwrap().clone(),
        Type::new_tuple([array_type(2, cell_type(bool_t())), other]),
    );
    pass.run(&mut graph).unwrap();
    graph.validate().unwrap();
}

#[test]
fn cell_read_requires_a_copy_recipe_for_a_linear_replacement() {
    let mut graph = read_cell_graph(usize_t());
    let mut pass = ReplaceTypes::default();
    pass.set_replace_type(usize_t().as_extension().unwrap().clone(), qb_t());
    assert_eq!(
        pass.run(&mut graph),
        Err(ReplaceTypesError::LinearizeError(
            LinearizeError::NeedCopyDiscard(Box::new(qb_t()))
        ))
    );
}

#[test]
fn repeated_tuple_discards_share_the_array_helper() {
    let builder = DFGBuilder::new(inout_sig([usize_t(), usize_t()], [])).unwrap();
    let mut graph = builder.finish_hugr_with_outputs([]).unwrap();
    let mut pass = ReplaceTypes::default();
    register_cell_ownership(&mut pass);
    let handle = cell_type(bool_t());
    pass.set_replace_type(
        usize_t().as_extension().unwrap().clone(),
        Type::new_tuple([array_type(2, handle.clone()), handle]),
    );
    pass.run(&mut graph).unwrap();
    graph.validate().unwrap();
}
