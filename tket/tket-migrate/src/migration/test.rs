use super::{
    Migration,
    test_helpers::{bool_cfg_graph, bool_graph, identity_graph},
};
use crate::{
    extension_loading::{load_outdated_hugr, load_outdated_package},
    update_maps::{OpMapping, OpReplacementTemplate, SimpleTemplate},
};
use hugr::{
    Hugr, HugrView,
    envelope::EnvelopeConfig,
    extension::Version,
    hugr::hugrmut::HugrMut,
    ops::{DataflowOpTrait, OpTrait},
    package::Package,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    error::Error,
};
use tket::passes::replace_types::NodeTemplate;

/// Migrates a graph directly and after loading it with the bundled definitions.
fn migrate_from_hugr_and_bytes(hugr: Hugr) -> Result<[Hugr; 2], Box<dyn Error>> {
    // Package::from_hugr omits extension definitions, so loading the bytes
    // must resolve the legacy operations and types from the bundled registry.
    let package = Package::from_hugr(hugr.clone());
    assert!(package.extensions.is_empty());
    let mut bytes = Vec::new();
    package.store(&mut bytes, EnvelopeConfig::text())?;
    assert!(Hugr::load(bytes.as_slice(), None).is_err());
    let loaded = load_outdated_hugr(bytes.as_slice())?;
    let migration = Migration::default();
    Ok([migration.apply(hugr)?, migration.apply(loaded)?])
}

#[test]
fn empty_maps_preserve_an_existing_graph() -> Result<(), Box<dyn Error>> {
    // Keep real old-extension operations: migration must not change them.
    let hugr = bool_graph()?;
    let before = hugr.mermaid_string();
    let new_hugr = Migration::new_empty().apply(hugr)?;
    new_hugr.validate()?;
    assert_eq!(new_hugr.mermaid_string(), before);
    Ok(())
}

#[test]
fn migration_preserves_custom_extensions() -> Result<(), Box<dyn Error>> {
    let bytes = include_bytes!("../../tests/fixtures/bool-0.2.0-custom.hugr").as_slice();
    let hugr = Hugr::load(bytes, None)?;
    hugr.validate()?;
    let custom_op = hugr
        .extensions()
        .get("custom")
        .unwrap()
        .instantiate_extension_op("identity", [])?;

    // The custom extension is supplied by the input package.
    let loaded = load_outdated_hugr(bytes)?;
    let migration = Migration::default();
    for migrated in [migration.apply(hugr)?, migration.apply(loaded)?] {
        migrated.validate()?;
        assert!(migrated.extensions().contains("custom"));
        assert!(
            migrated
                .nodes()
                .any(|node| { migrated.get_optype(node).as_extension_op() == Some(&custom_op) })
        );
        assert!(!migrated.extensions().contains("tket.bool"));
    }
    Ok(())
}

#[test]
/// Test composition of default and added rules not -> Not -> Empty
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

#[test]
/// Test that signatures are updated correctly
fn migrate_boolean_dataflow_and_control_flow() -> Result<(), Box<dyn Error>> {
    for hugr in [bool_graph()?, bool_cfg_graph()?] {
        hugr.validate()?;
        for migrated in migrate_from_hugr_and_bytes(hugr)? {
            migrated.validate()?;
            assert!(migrated.nodes().all(|node| {
                migrated
                    .get_optype(node)
                    .as_extension_op()
                    .is_none_or(|op| op.extension_id().to_string() != "tket.bool")
            }));
        }
    }
    Ok(())
}

/// Test updating a whole package.
///
/// Note: We don't currently update the bundled extension definitions within the
/// package.
#[test]
fn migrate_package_with_multiple_modules() -> Result<(), Box<dyn Error>> {
    let package = Package::new([bool_graph()?, bool_cfg_graph()?]);
    let bytes = package.store_str(EnvelopeConfig::text())?;
    assert!(Package::load(bytes.as_bytes(), None).is_err());

    let loaded = load_outdated_package(bytes.as_bytes())?;
    assert_eq!(loaded.modules.len(), 2);
    for module in &loaded.modules {
        assert!(module.extensions().contains("tket.bool"));
    }

    let migrated = Migration::default().apply_pkg(loaded)?;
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

/// Checks that migration preserves the wiring and angle expression of an `H`–`Rz` circuit
/// for both in-memory and serialized HUGRs.
#[test]
fn migrate_quantum_circuit_with_symbolic_rotation() -> Result<(), Box<dyn Error>> {
    let hugr = Hugr::load(
        include_bytes!("../../tests/fixtures/quantum-0.2.1-symbolic-rotation.hugr").as_slice(),
        None,
    )?;
    let expression = "theta + pi/4";
    hugr.validate()?;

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
        assert_eq!(angle.args(), &[expression.into()]);
    }
    Ok(())
}

#[test]
fn migrate_quantum_operations_to_corresponding_new_operations() -> Result<(), Box<dyn Error>> {
    let hugr = Hugr::load(
        include_bytes!("../../tests/fixtures/quantum-0.2.1-operations.hugr").as_slice(),
        None,
    )?;
    hugr.validate()?;

    let target = &tket::extension::TKET_EXTENSION;
    let source_version = Version::new(0, 2, 1);
    let source = hugr
        .extensions()
        .get_exact(target.name(), &source_version)
        .unwrap();
    let mut names: BTreeSet<_> = source.operations().map(|(name, _)| name.as_str()).collect();
    // MeasureFree has a compound replacement tested separately.
    names.remove("MeasureFree");

    // The fixture uses one function per operation to keep their inputs and outputs separate.
    let mut expected = BTreeMap::new();
    for op in hugr
        .nodes()
        .filter_map(|node| hugr.get_optype(node).as_extension_op())
    {
        assert_eq!(op.extension_id(), source.name());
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
            assert!(seen.insert(name), "Multiple operations in {name}");
            let (replacement, signature) = &expected[name];
            assert_eq!(op, replacement, "Incorrect replacement for {name}");
            assert_eq!(op.extension_version(), Version::new(0, 3, 0), "{name}");
            assert_eq!(
                function.signature().body(),
                signature,
                "Migration changed the signature of {name}",
            );
        }
        assert_eq!(seen.len(), expected.len());
    }
    Ok(())
}

#[test]
fn migrate_quantum_measurement_to_new_extension_version() -> Result<(), Box<dyn Error>> {
    let hugr = Hugr::load(
        include_bytes!("../../tests/fixtures/quantum-0.2.1-measurement.hugr").as_slice(),
        None,
    )?;
    hugr.validate()?;
    for migrated in migrate_from_hugr_and_bytes(hugr)? {
        migrated.validate()?;
        let operations = migrated
            .nodes()
            .filter_map(|node| migrated.get_optype(node).as_extension_op())
            .collect::<Vec<_>>();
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
