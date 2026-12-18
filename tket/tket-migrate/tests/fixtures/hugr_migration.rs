//! Test extension migrations on Python-generated HUGRs.

use super::Migration;
use crate::{
    extension_loading::{MIGRATION_EXTENSION_REGISTRY, load_outdated_hugr, load_outdated_package},
    update_maps::{OpMapping, OpReplacementTemplate, SimpleTemplate},
};
use hugr::{
    Extension, Hugr, HugrView,
    envelope::EnvelopeConfig,
    extension::Version,
    hugr::hugrmut::HugrMut,
    ops::{DataflowOpTrait, ExtensionOp, OpTrait},
    package::Package,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    error::Error,
};
use tket::passes::replace_types::NodeTemplate;

/// Exercise the in-memory API and the bytes API with registry-only resolution.
fn migrate_from_hugr_and_bytes(hugr: Hugr) -> Result<[Hugr; 2], Box<dyn Error>> {
    hugr.validate()?;
    let mut bytes = Vec::new();
    Package::from_hugr(hugr.clone()).store(&mut bytes, EnvelopeConfig::text())?;
    assert!(Hugr::load(bytes.as_slice(), None).is_err());
    let loaded = load_outdated_hugr(bytes.as_slice())?;
    let migration = Migration::new();
    Ok([migration.apply(hugr)?, migration.apply(loaded)?])
}

/// Iterate over the extension operations whose names, versions, or arguments the tests inspect.
fn extension_ops(hugr: &Hugr) -> impl Iterator<Item = &ExtensionOp> {
    hugr.nodes()
        .filter_map(|node| hugr.get_optype(node).as_extension_op())
}

/// Each function wraps one operation. Check the fixture covers every definition
/// and each replacement retains the operation arguments and function signature.
fn check_operation_migration(
    hugr: Hugr,
    target: &Extension,
    source_version: Version,
) -> Result<(), Box<dyn Error>> {
    let source = hugr
        .extensions()
        .get_exact(target.name(), &source_version)
        .unwrap();
    let mut names: BTreeSet<_> = source.operations().map(|(name, _)| name.as_str()).collect();
    if target.name() == tket::extension::TKET_EXTENSION.name() {
        names.remove("MeasureFree");
    }

    let mut expected = BTreeMap::new();
    for op in extension_ops(&hugr) {
        assert_eq!(op.extension_id(), target.name());
        assert_eq!(op.extension_version(), source_version);
        let name = op.unqualified_id();
        assert!(names.remove(name), "Unexpected or repeated {name}");
        expected.insert(
            name.to_string(),
            (
                target.instantiate_extension_op(name, op.args().to_vec())?,
                op.signature().into_owned(),
            ),
        );
    }
    assert!(names.is_empty(), "Missing operations: {names:?}");

    for migrated in migrate_from_hugr_and_bytes(hugr)? {
        migrated.validate()?;
        let mut seen = BTreeSet::new();
        for node in migrated.nodes() {
            let Some(op) = migrated.get_optype(node).as_extension_op() else {
                continue;
            };
            let function = migrated
                .get_optype(migrated.get_parent(node).unwrap())
                .as_func_defn()
                .unwrap();
            let name = function.func_name();
            assert!(seen.insert(name));
            let (replacement, signature) = &expected[name];
            assert_eq!(op, replacement, "{name}");
            assert_eq!(&op.extension_version(), target.version(), "{name}");
            assert_eq!(function.signature().body(), signature, "{name}");
        }
        assert_eq!(seen.len(), expected.len());
    }
    Ok(())
}

/// Check every one-to-one quantum operation migration from 0.2.1 to 0.3.0.
/// Each operation keeps its arguments and its enclosing function's signature.
/// The measurement fixture covers the compound replacement for `MeasureFree`.
#[test]
fn migrate_quantum_operations_to_corresponding_new_operations() -> Result<(), Box<dyn Error>> {
    check_operation_migration(
        Hugr::load(
            include_bytes!("quantum-0.2.1-operations.hugr").as_slice(),
            None,
        )?,
        &tket::extension::TKET_EXTENSION,
        Version::new(0, 2, 1),
    )
}

/// Load the legacy Boolean logic chain used to exercise custom migration rules.
fn bool_graph() -> Result<Hugr, Box<dyn Error>> {
    Ok(Hugr::load(
        include_bytes!("bool-0.2.0-dataflow.hugr").as_slice(),
        None,
    )?)
}

/// Load a graph that wires its Boolean input directly to its output.
fn identity_graph() -> Result<Hugr, Box<dyn Error>> {
    Ok(Hugr::load(
        include_bytes!("identity.hugr").as_slice(),
        None,
    )?)
}

/// Check that applying an empty rule set preserves the legacy Boolean graph
/// by comparing its Mermaid rendering before and after migration.
#[test]
fn empty_maps_preserve_an_existing_graph() -> Result<(), Box<dyn Error>> {
    let hugr = bool_graph()?;
    let before = hugr.mermaid_string();
    let new_hugr = Migration::new_empty().apply(hugr)?;
    new_hugr.validate()?;
    assert_eq!(new_hugr.mermaid_string(), before);
    Ok(())
}

/// Apply the same extended migration to two copies of the Boolean graph.
/// Each time the added rule removes the `logic.Not` produced by the default
/// rules, while the migrated `And` operation remains.
#[test]
fn extended_default_migration_can_be_reused() -> Result<(), Box<dyn Error>> {
    let mut migration = Migration::default();
    // The default rules turn the legacy `not` into `logic.Not`.
    let mut ops = OpMapping::new("logic".into(), Version::new(0, 1, 0));
    ops.insert("Not", OpReplacementTemplate::Simple(SimpleTemplate::Empty));
    migration.add_op_mapping(ops);

    let graph = bool_graph()?;
    for hugr in [graph.clone(), graph] {
        let migrated = migration.apply(hugr)?;
        let names: Vec<_> = migrated
            .nodes()
            .filter_map(|n| migrated.get_optype(n).as_extension_op())
            .map(|op| op.unqualified_id().to_string())
            .collect();
        assert!(names.iter().any(|name| name == "And"));
        assert!(names.iter().all(|name| name != "Not"));
    }
    Ok(())
}

/// Register a valid replacement for `logic.Not` and apply it to the identity
/// graph, which has no such operation. Its Mermaid rendering must stay identical.
#[test]
fn valid_mapping_for_unused_operation_preserves_graph() -> Result<(), Box<dyn Error>> {
    let mut hugr = identity_graph()?;
    hugr.use_extensions([hugr::std_extensions::logic::EXTENSION.clone()]);
    let before = hugr.mermaid_string();
    let mut ops = OpMapping::new("logic".into(), Version::new(0, 1, 0));
    ops.insert(
        "Not",
        OpReplacementTemplate::Simple(SimpleTemplate::TemplateInstance(NodeTemplate::linked_hugr(
            identity_graph()?,
        ))),
    );
    let mut migration = Migration::new_empty();
    migration.add_op_mapping(ops);
    let new_hugr = migration.apply(hugr)?;
    new_hugr.validate()?;
    assert_eq!(new_hugr.mermaid_string(), before);
    Ok(())
}

/// Check that both migration APIs upgrade all six compute operations and their
/// returned handles, preserving the numeric lookup ID and the `decode` call's wiring.
#[test]
fn migrate_historical_compute_graphs() -> Result<(), Box<dyn Error>> {
    use hugr::extension::prelude::option_type;
    use hugr::std_extensions::arithmetic::int_types::INT_TYPES;
    use hugr::types::{Type, TypeArg, TypeRow};

    /// Check that each of the six expected operations occurs once and belongs to
    /// the specified extension version. Checking the legacy version first catches
    /// fixtures that already resolve to the target version before migration.
    fn check_operations(hugr: &Hugr, name: &str, version: &Version) {
        let mut names = Vec::new();
        for operation in extension_ops(hugr) {
            assert_eq!(operation.extension_id().to_string(), name);
            assert_eq!(&operation.extension_version(), version);
            if operation.unqualified_id() == "lookup_by_id" {
                assert_eq!(operation.args()[0], 42_u64.into());
            }
            names.push(operation.unqualified_id());
        }
        names.sort_unstable();
        assert_eq!(
            names,
            [
                "call",
                "dispose_context",
                "get_context",
                "lookup_by_id",
                "lookup_by_name",
                "read_result"
            ]
        );
    }

    for (bytes, name, old, new) in [
        (
            include_bytes!("gpu-0.1.1.hugr").as_slice(),
            "tket.gpu",
            Version::new(0, 1, 1),
            Version::new(0, 2, 0),
        ),
        (
            include_bytes!("wasm-0.4.1.hugr").as_slice(),
            "tket.wasm",
            Version::new(0, 4, 1),
            Version::new(0, 5, 0),
        ),
    ] {
        // The fixture uses unversioned symbols. Supply only the legacy compute
        // definition, with its historical type rows normalized for this loader.
        let mut registry = hugr::std_extensions::STD_REG.clone();
        registry.register(
            MIGRATION_EXTENSION_REGISTRY
                .get_exact(name, &old)
                .unwrap()
                .clone(),
        );
        let source = Hugr::load(bytes, Some(&registry))?;
        check_operations(&source, name, &old);

        let target = MIGRATION_EXTENSION_REGISTRY.get_exact(name, &new).unwrap();
        let context = Type::from(target.get_type("context").unwrap().instantiate([])?);
        let int = INT_TYPES[5].clone();
        let row = TypeArg::new_list([int.clone()]);
        let func = target
            .get_type("func")
            .unwrap()
            .instantiate([row.clone(), row])?;
        let outputs = TypeRow::from([int, option_type([context]).into(), func.into()]);
        let migrated = migrate_from_hugr_and_bytes(source)?;
        // Also check that the original unversioned package still loads end to end.
        let loaded = Migration::new().apply(load_outdated_hugr(bytes)?)?;
        for hugr in migrated.into_iter().chain([loaded]) {
            check_operations(&hugr, name, &new);
            assert_eq!(
                hugr.signature(hugr.entrypoint()).unwrap().output(),
                &outputs
            );

            let [input, output] = hugr.get_io(hugr.entrypoint()).unwrap();
            let (read, port) = hugr.single_linked_output(output, 0).unwrap();
            assert_eq!(port, 1.into());
            let (call, _) = hugr.single_linked_output(read, 0).unwrap();
            let (lookup, _) = hugr.single_linked_output(call, 1).unwrap();
            assert_eq!(
                hugr.single_linked_output(lookup, 0),
                Some((input, 0.into()))
            );
            assert_eq!(hugr.single_linked_output(call, 0), Some((input, 1.into())));
            assert_eq!(hugr.single_linked_output(call, 2), Some((input, 2.into())));
            assert_eq!(
                hugr.get_optype(read)
                    .as_extension_op()
                    .unwrap()
                    .unqualified_id(),
                "read_result"
            );
            assert_eq!(
                hugr.get_optype(call)
                    .as_extension_op()
                    .unwrap()
                    .unqualified_id(),
                "call"
            );
            let lookup = hugr.get_optype(lookup).as_extension_op().unwrap();
            assert_eq!(lookup.unqualified_id(), "lookup_by_name");
            assert_eq!(lookup.args()[0], "decode".into());
        }
    }
    Ok(())
}

/// Load each fixture with only its bundled legacy compute definition. The context
/// consumed by `dispose_context` and the nested result handle passed through the
/// graph must both acquire the target version, including the function's type rows.
#[test]
fn migrate_legacy_compute_handle_types() -> Result<(), Box<dyn Error>> {
    use crate::extension_loading::get_extension;
    use hugr::types::{Signature, Type, TypeArg};

    fn signature(ext: &Extension) -> Result<Signature, Box<dyn Error>> {
        let context = Type::from(ext.get_type("context").unwrap().instantiate([])?);
        let module = Type::from(ext.get_type("module").unwrap().instantiate([])?);
        let func = ext.get_type("func").unwrap().instantiate([
            TypeArg::new_list([module]),
            TypeArg::new_list([context.clone()]),
        ])?;
        let result = Type::from(
            ext.get_type("result")
                .unwrap()
                .instantiate([TypeArg::new_list([Type::from(func)])])?,
        );
        Ok(Signature::new([context, result.clone()], [result]))
    }

    for (bytes, name, old, new) in [
        (
            include_bytes!("gpu-0.1.1-handles.hugr").as_slice(),
            "tket.gpu",
            Version::new(0, 1, 1),
            Version::new(0, 2, 0),
        ),
        (
            include_bytes!("wasm-0.4.1-handles.hugr").as_slice(),
            "tket.wasm",
            Version::new(0, 4, 1),
            Version::new(0, 5, 0),
        ),
    ] {
        let hugr = Hugr::load(bytes, None)?;
        assert_eq!(
            hugr.signature(hugr.entrypoint()).unwrap().as_ref(),
            &signature(get_extension(name, &old)?)?
        );
        assert_eq!(
            extension_ops(&hugr).next().unwrap().extension_version(),
            old
        );
        let expected = signature(get_extension(name, &new)?)?;
        for migrated in migrate_from_hugr_and_bytes(hugr)? {
            assert_eq!(
                migrated.signature(migrated.entrypoint()).unwrap().as_ref(),
                &expected
            );
            let dispose = extension_ops(&migrated).next().unwrap();
            assert_eq!(dispose.unqualified_id(), "dispose_context");
            assert_eq!(dispose.extension_version(), new);
        }
    }
    Ok(())
}

/// Load a legacy GPU or WASM module constant and verify that both migration
/// APIs update the constant and its loader while preserving the serialized payload.
#[test]
fn migrate_compute_module_constants() -> Result<(), Box<dyn Error>> {
    use crate::extension_loading::get_extension;
    use hugr::ops::constant::CustomSerialized;
    use hugr::types::Type;

    for (bytes, name, old, new) in [
        (
            include_bytes!("gpu-0.1.1-module-constant.hugr").as_slice(),
            "tket.gpu",
            Version::new(0, 1, 1),
            Version::new(0, 2, 0),
        ),
        (
            include_bytes!("wasm-0.4.1-module-constant.hugr").as_slice(),
            "tket.wasm",
            Version::new(0, 4, 1),
            Version::new(0, 5, 0),
        ),
    ] {
        let payload = |hugr: &Hugr, version: &Version| -> Result<_, Box<dyn Error>> {
            let ty = Type::from(
                get_extension(name, version)?
                    .get_type("module")
                    .unwrap()
                    .instantiate([])?,
            );
            let [_, output] = hugr.get_io(hugr.entrypoint()).unwrap();
            let (load, _) = hugr.single_linked_output(output, 0).unwrap();
            assert_eq!(
                hugr.get_optype(load).as_load_constant().unwrap().datatype,
                ty
            );
            let source = hugr.static_source(load).unwrap();
            let constant = hugr.get_optype(source).as_const().unwrap();
            assert_eq!(constant.get_type(), ty);
            Ok(constant
                .get_custom_value::<CustomSerialized>()
                .unwrap()
                .value()
                .clone())
        };
        let hugr = Hugr::load(bytes, None)?;
        let original = payload(&hugr, &old)?;
        for migrated in migrate_from_hugr_and_bytes(hugr)? {
            assert_eq!(payload(&migrated, &new)?, original);
        }
    }
    Ok(())
}

/// Migrate legacy Boolean logic and a `ConstBool(true)` literal in a dataflow graph,
/// and Boolean values passed through two control-flow graphs with nested dataflow.
/// Both results must validate and have no remaining `tket.bool` dependency.
#[test]
fn migrate_boolean_dataflow_and_control_flow() -> Result<(), Box<dyn Error>> {
    for bytes in [
        include_bytes!("bool-0.2.0-dataflow.hugr").as_slice(),
        include_bytes!("bool-0.2.0-control-flow.hugr").as_slice(),
    ] {
        let hugr = Hugr::load(bytes, None)?;
        for migrated in migrate_from_hugr_and_bytes(hugr)? {
            migrated.validate()?;
            assert!(!migrated.extensions().contains("tket.bool"));
        }
    }
    Ok(())
}

/// Test updating every module in a package.
#[test]
fn migrate_package_with_multiple_modules() -> Result<(), Box<dyn Error>> {
    let package = Package::new([
        Hugr::load(include_bytes!("bool-0.2.0-dataflow.hugr").as_slice(), None)?,
        Hugr::load(
            include_bytes!("bool-0.2.0-control-flow.hugr").as_slice(),
            None,
        )?,
    ]);
    let bytes = package.store_str(EnvelopeConfig::text())?;
    assert!(Package::load(bytes.as_bytes(), None).is_err());

    let loaded = load_outdated_package(bytes.as_bytes())?;
    assert_eq!(loaded.modules.len(), 2);
    for module in &loaded.modules {
        assert!(module.extensions().contains("tket.bool"));
    }

    let migrated = Migration::new().apply_pkg(loaded)?;
    migrated.validate()?;
    assert_eq!(migrated.modules.len(), 2);
    for (module, original) in migrated.modules.iter().zip(&package.modules) {
        assert_eq!(
            module.entrypoint_optype().tag(),
            original.entrypoint_optype().tag()
        );
        assert!(!module.extensions().contains("tket.bool"));
    }
    Ok(())
}

/// Check that migrating the legacy Boolean conversions preserves the input
/// package's custom extension and its `identity` operation in both migration APIs.
#[test]
fn migration_preserves_custom_extensions() -> Result<(), Box<dyn Error>> {
    let bytes = include_bytes!("bool-0.2.0-custom.hugr").as_slice();
    let hugr = Hugr::load(bytes, None)?;
    let custom_op = hugr
        .extensions()
        .get("custom")
        .unwrap()
        .instantiate_extension_op("identity", [])?;
    // The custom extension is supplied only by the input package.
    let migration = Migration::new();
    let loaded = load_outdated_hugr(bytes)?;
    for migrated in [migration.apply(hugr)?, migration.apply(loaded)?] {
        migrated.validate()?;
        assert!(migrated.extensions().contains("custom"));
        assert!(extension_ops(&migrated).any(|op| op == &custom_op));
        assert!(!migrated.extensions().contains("tket.bool"));
    }
    Ok(())
}

/// Trace the migrated qubit from the input through `H` and `Rz` to the output.
/// The gates and `symbolic_angle` must use 0.3.0, and the angle must retain
/// the expression `theta + pi/4`.
#[test]
fn migrate_quantum_circuit_with_symbolic_rotation() -> Result<(), Box<dyn Error>> {
    let hugr = Hugr::load(
        include_bytes!("quantum-0.2.1-symbolic-rotation.hugr").as_slice(),
        None,
    )?;
    for migrated in migrate_from_hugr_and_bytes(hugr)? {
        let [input, output] = migrated.get_io(migrated.entrypoint()).unwrap();
        let (rz, _) = migrated.single_linked_output(output, 0).unwrap();
        let (h, _) = migrated.single_linked_output(rz, 0).unwrap();
        let (angle, _) = migrated.single_linked_output(rz, 1).unwrap();
        assert_eq!(migrated.single_linked_output(h, 0), Some((input, 0.into())));

        for (node, name) in [(h, "H"), (angle, "symbolic_angle"), (rz, "Rz")] {
            let op = migrated.get_optype(node).as_extension_op().unwrap();
            assert_eq!(op.extension_id(), tket::extension::TKET_EXTENSION.name());
            assert_eq!(op.extension_version(), Version::new(0, 3, 0));
            assert_eq!(op.unqualified_id(), name);
        }
        let angle = migrated.get_optype(angle).as_extension_op().unwrap();
        assert_eq!(angle.args(), &["theta + pi/4".into()]);
    }
    Ok(())
}

/// Check the compound replacement for a legacy `MeasureFree`. The migrated
/// graph must contain `MeasureFree` at 0.3.0 and `tket.measurement.Read`,
/// with no remaining `tket.bool` operations.
#[test]
fn migrate_quantum_measurement_to_new_extension_version() -> Result<(), Box<dyn Error>> {
    let hugr = Hugr::load(
        include_bytes!("quantum-0.2.1-measurement.hugr").as_slice(),
        None,
    )?;
    for migrated in migrate_from_hugr_and_bytes(hugr)? {
        migrated.validate()?;
        let operations = extension_ops(&migrated).collect::<Vec<_>>();
        let measurement = operations
            .iter()
            .find(|op| op.unqualified_id() == "MeasureFree")
            .expect("Measurement must remain in the migrated graph");
        assert_eq!(measurement.extension_version(), Version::new(0, 3, 0));
        assert!(operations.iter().any(|op| {
            op.extension_id().to_string() == "tket.measurement" && op.unqualified_id() == "Read"
        }));
        assert!(
            operations
                .iter()
                .all(|op| op.extension_id().to_string() != "tket.bool")
        );
    }
    Ok(())
}
