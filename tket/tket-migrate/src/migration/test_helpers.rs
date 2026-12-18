use crate::default_maps::ConstBool;
use hugr::{
    Extension, Hugr,
    builder::{
        DFGBuilder, Dataflow, DataflowHugr, DataflowSubContainer, FunctionBuilder, SubContainer,
    },
    extension::{ExtensionRegistry, Version, prelude::bool_t, resolution::WeakExtensionRegistry},
    std_extensions::{STD_REG, logic::LogicOp},
    types::{Signature, Type},
};
use std::{error::Error, fs::File, io::BufReader, path::PathBuf};

const QUANTUM_EXTENSION: &str = "tket.quantum";
const BOOL_EXTENSION: &str = "tket.bool";

pub(super) fn load_registry(paths: &[PathBuf]) -> Result<ExtensionRegistry, Box<dyn Error>> {
    let mut registry = STD_REG.to_owned();
    let extensions = paths
        .iter()
        .map(|path| -> Result<Extension, Box<dyn Error>> {
            Ok(serde_json::from_reader(BufReader::new(File::open(path)?))?)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let custom_extensions = ExtensionRegistry::new_with_extension_resolution(
        extensions,
        &WeakExtensionRegistry::from(&registry),
    )?;
    registry.extend(custom_extensions.clone());
    Ok(registry)
}

/// Builds a `tket.quantum@0.2.1` graph that allocates a qubit, applies H, and
/// measures it with `MeasureFree`, then reads and negates the `tket.bool@0.2.0` result.
pub(super) fn build_old_hugr(registry: &ExtensionRegistry) -> Result<Hugr, Box<dyn Error>> {
    let quantum = registry
        .get(QUANTUM_EXTENSION)
        .ok_or("tket.quantum is missing from the registry")?;
    let bool_extension = registry
        .get(BOOL_EXTENSION)
        .ok_or("tket.bool is missing from the registry")?;
    assert_eq!(
        quantum.version(),
        &Version::new(0, 2, 1),
        "{QUANTUM_EXTENSION}"
    );
    assert_eq!(
        bool_extension.version(),
        &Version::new(0, 2, 0),
        "{BOOL_EXTENSION}"
    );
    let qalloc = quantum.instantiate_extension_op("QAlloc", [])?;
    let h = quantum.instantiate_extension_op("H", [])?;
    let measure_free = quantum.instantiate_extension_op("MeasureFree", [])?;
    let read = bool_extension.instantiate_extension_op("read", [])?;

    let mut builder = DFGBuilder::new(Signature::new(vec![], vec![]))?;
    let qubit = builder.add_dataflow_op(qalloc, [])?.out_wire(0);
    let qubit = builder.add_dataflow_op(h, [qubit])?.out_wire(0);
    let measurement = builder.add_dataflow_op(measure_free, [qubit])?.out_wire(0);
    let boolean = builder.add_dataflow_op(read, [measurement])?.out_wire(0);
    builder.add_dataflow_op(LogicOp::Not, [boolean])?;
    Ok(builder.finish_hugr_with_outputs([])?)
}

/// Builds a dataflow graph that converts five HUGR booleans to `tket.bool@0.2.0`,
/// combines them with legacy logic operations and a loaded `ConstBool(true)`,
/// and reads the result back as a HUGR boolean.
pub(super) fn build_legacy_bool_hugr(registry: &ExtensionRegistry) -> Result<Hugr, Box<dyn Error>> {
    let bool_extension = registry
        .get(BOOL_EXTENSION)
        .ok_or("tket.bool is missing from the registry")?;
    assert_eq!(
        bool_extension.version(),
        &Version::new(0, 2, 0),
        "{BOOL_EXTENSION}"
    );
    let make_opaque = bool_extension.instantiate_extension_op("make_opaque", [])?;
    let not = bool_extension.instantiate_extension_op("not", [])?;
    let and = bool_extension.instantiate_extension_op("and", [])?;
    let eq = bool_extension.instantiate_extension_op("eq", [])?;
    let or = bool_extension.instantiate_extension_op("or", [])?;
    let xor = bool_extension.instantiate_extension_op("xor", [])?;
    let read = bool_extension.instantiate_extension_op("read", [])?;

    let mut builder = DFGBuilder::new(Signature::new(vec![bool_t(); 5], [bool_t()]))?;
    let inputs = builder.input_wires();
    let mut values = Vec::with_capacity(inputs.len());
    for input in inputs {
        values.push(
            builder
                .add_dataflow_op(make_opaque.clone(), [input])?
                .out_wire(0),
        );
    }

    let value = builder.add_dataflow_op(not, [values[0]])?.out_wire(0);
    let value = builder
        .add_dataflow_op(and.clone(), [value, values[1]])?
        .out_wire(0);
    let value = builder.add_dataflow_op(eq, [value, values[2]])?.out_wire(0);
    let value = builder.add_dataflow_op(or, [value, values[3]])?.out_wire(0);
    let value = builder
        .add_dataflow_op(xor, [value, values[4]])?
        .out_wire(0);
    let truth = builder.add_load_value(ConstBool(true));
    let value = builder.add_dataflow_op(and, [value, truth])?.out_wire(0);
    let output = builder.add_dataflow_op(read, [value])?.out_wire(0);

    Ok(builder.finish_hugr_with_outputs([output])?)
}

pub(super) fn build_bool_cfg_hugr(registry: &ExtensionRegistry) -> Result<Hugr, Box<dyn Error>> {
    let bool_extension = registry
        .get(BOOL_EXTENSION)
        .ok_or("tket.bool is missing from the registry")?;
    let boolean: Type = bool_extension
        .get_type("bool")
        .ok_or("tket.bool.bool is missing from the extension")?
        .instantiate([])?
        .into();
    let not = bool_extension.instantiate_extension_op("not", [])?;
    let signature = Signature::new([boolean.clone()], [boolean.clone()]);
    let mut function = FunctionBuilder::new("bool_cfg", signature.clone())?;
    let [mut value] = function.input_wires_arr();

    for _ in 0..2 {
        let mut cfg = function.cfg_builder([(boolean.clone(), value)], [boolean.clone()].into())?;
        let mut block = cfg.entry_builder([vec![].into()], [boolean.clone()].into())?;
        let [input] = block.input_wires_arr();
        let mut dfg = block.dfg_builder(signature.clone(), [input])?;
        let [input] = dfg.input_wires_arr();
        let result = dfg.add_dataflow_op(not.clone(), [input])?.out_wire(0);
        let dfg = dfg.finish_with_outputs([result])?;
        let tag = block.make_sum(0, [vec![].into()], [])?;
        let block = block.finish_with_outputs(tag, dfg.outputs())?;
        cfg.branch(&block, 0, &cfg.exit_block())?;
        value = cfg.finish_sub_container()?.out_wire(0);
    }

    Ok(function.finish_hugr_with_outputs([value])?)
}

/// Builds the legacy boolean dataflow graph using the bundled `tket.bool@0.2.0` definition.
pub(crate) fn bool_graph() -> Result<Hugr, Box<dyn Error>> {
    let fixture = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("extensions/tket/bool-0.2.0.json");
    let registry = load_registry(&[fixture])?;
    build_legacy_bool_hugr(&registry)
}

pub(super) fn identity_graph() -> Result<Hugr, Box<dyn Error>> {
    let builder = DFGBuilder::new(Signature::new_endo([bool_t()]))?;
    let inputs = builder.input_wires();
    Ok(builder.finish_hugr_with_outputs(inputs)?)
}
