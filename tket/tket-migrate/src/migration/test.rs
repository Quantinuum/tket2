use super::{Migration, test_helpers::*};
use crate::{
    extension_loading::{load_outdated_hugr, load_outdated_package},
    update_maps::{OpMapping, OpReplacementTemplate, SimpleTemplate},
};
use hugr::{
    Extension, Hugr, HugrView,
    builder::{DFGBuilder, Dataflow, DataflowHugr},
    envelope::EnvelopeConfig,
    extension::{Version, prelude::bool_t},
    hugr::hugrmut::HugrMut,
    ops::{DataflowOpTrait, OpTrait},
    package::Package,
    types::Signature,
};
use std::{error::Error, path::PathBuf};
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
    let extension = Extension::new_arc(
        "custom".try_into()?,
        Version::new(0, 1, 0),
        |extension, weak| {
            extension
                .add_op(
                    "identity".into(),
                    String::new(),
                    Signature::new_endo([bool_t()]),
                    weak,
                )
                .unwrap();
        },
    );
    let custom_op = extension.instantiate_extension_op("identity", [])?;
    let legacy = crate::extension_loading::get_extension("tket.bool", &Version::new(0, 2, 0))?;
    let mut builder = DFGBuilder::new(Signature::new_endo([bool_t()]))?;
    let [input] = builder.input_wires_arr();
    let value = builder
        .add_dataflow_op(legacy.instantiate_extension_op("make_opaque", [])?, [input])?
        .out_wire(0);
    let value = builder
        .add_dataflow_op(legacy.instantiate_extension_op("read", [])?, [value])?
        .out_wire(0);
    let output = builder
        .add_dataflow_op(custom_op.clone(), [value])?
        .out_wire(0);
    let hugr = builder.finish_hugr_with_outputs([output])?;
    hugr.validate()?;

    // Include the custom definition so the serialized input is self-contained.
    let mut package = Package::from_hugr(hugr.clone());
    package.extensions = hugr.extensions().clone();
    let mut bytes = Vec::new();
    package.store(&mut bytes, EnvelopeConfig::text())?;

    let loaded = load_outdated_hugr(bytes.as_slice())?;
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
    let fixture = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("extensions/tket/bool-0.2.0.json");
    let registry = load_registry(&[fixture])?;
    for hugr in [
        build_legacy_bool_hugr(&registry)?,
        build_bool_cfg_hugr(&registry)?,
    ] {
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
    let fixture = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("extensions/tket/bool-0.2.0.json");
    let registry = load_registry(&[fixture])?;
    let package = Package::new([
        build_legacy_bool_hugr(&registry)?,
        build_bool_cfg_hugr(&registry)?,
    ]);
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
    use hugr::{extension::prelude::qb_t, types::Signature};

    let quantum = crate::extension_loading::get_extension("tket.quantum", &Version::new(0, 2, 1))?;
    let expression = "theta + pi/4".to_owned();
    let h = quantum.instantiate_extension_op("H", [])?;
    let angle = quantum.instantiate_extension_op("symbolic_angle", [expression.clone().into()])?;
    let rz = quantum.instantiate_extension_op("Rz", [])?;

    let mut builder = DFGBuilder::new(Signature::new_endo([qb_t()]))?;
    let [qubit] = builder.input_wires_arr();
    let qubit = builder.add_dataflow_op(h, [qubit])?.out_wire(0);
    let angle = builder.add_dataflow_op(angle, [])?.out_wire(0);
    let rotated = builder.add_dataflow_op(rz, [qubit, angle])?.out_wire(0);
    let hugr = builder.finish_hugr_with_outputs([rotated])?;
    hugr.validate()?;

    for migrated in migrate_from_hugr_and_bytes(hugr)? {
        let [input, output] = migrated.get_io(migrated.entrypoint()).unwrap();
        let (rz, _) = migrated.single_linked_output(output, 0).unwrap();
        let (h, _) = migrated.single_linked_output(rz, 0).unwrap();
        let (angle, _) = migrated.single_linked_output(rz, 1).unwrap();
        assert_eq!(migrated.single_linked_output(h, 0), Some((input, 0.into())));

        for (node, name) in [(h, "H"), (angle, "symbolic_angle"), (rz, "Rz")] {
            let op = migrated.get_optype(node).as_extension_op().unwrap();
            assert_eq!(op.extension_id(), quantum.name());
            assert_eq!(op.extension_version(), Version::new(0, 3, 0));
            assert_eq!(op.unqualified_id(), name);
        }
        let angle = migrated.get_optype(angle).as_extension_op().unwrap();
        assert_eq!(angle.args(), &[expression.clone().into()]);
    }
    Ok(())
}

#[test]
fn migrate_quantum_operations_to_corresponding_new_operations() -> Result<(), Box<dyn Error>> {
    let crate_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let registry = load_registry(&[
        crate_dir.join("extensions/tket/rotation-0.2.0.json"),
        crate_dir.join("extensions/tket/bool-0.2.0.json"),
        crate_dir.join("extensions/tket/quantum-0.2.1.json"),
    ])?;
    let quantum = registry
        .get_exact("tket.quantum", &Version::new(0, 2, 1))
        .unwrap();

    for (name, _) in quantum.operations() {
        // MeasureFree has a compound replacement tested separately.
        if name.as_str() == "MeasureFree" {
            continue;
        }
        let args = match name.as_str() {
            "symbolic_angle" => vec!["theta + pi/4".to_owned().into()],
            _ => vec![],
        };
        let old_op = quantum.instantiate_extension_op(name, args.clone())?;
        let signature = old_op.signature().into_owned();
        let mut builder = DFGBuilder::new(signature.clone())?;
        let inputs = builder.input_wires();
        let outputs = builder.add_dataflow_op(old_op, inputs)?.outputs();
        let hugr = builder.finish_hugr_with_outputs(outputs)?;
        hugr.validate()?;

        for migrated in migrate_from_hugr_and_bytes(hugr)? {
            migrated.validate()?;
            let operations = migrated
                .nodes()
                .filter_map(|node| migrated.get_optype(node).as_extension_op())
                .collect::<Vec<_>>();
            let expected =
                tket::extension::TKET_EXTENSION.instantiate_extension_op(name, args.clone())?;
            assert_eq!(
                operations,
                vec![&expected],
                "Incorrect replacement for {name}"
            );
            assert_eq!(
                operations[0].extension_version(),
                Version::new(0, 3, 0),
                "Extension version was not updated for {name}",
            );
            assert_eq!(
                migrated
                    .entrypoint_optype()
                    .dataflow_signature()
                    .unwrap()
                    .as_ref(),
                &signature,
                "Migration changed the signature of {name}",
            );
        }
    }
    Ok(())
}

#[test]
fn migrate_quantum_measurement_to_new_extension_version() -> Result<(), Box<dyn Error>> {
    let crate_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let registry = load_registry(&[
        crate_dir.join("extensions/tket/rotation-0.2.0.json"),
        crate_dir.join("extensions/tket/bool-0.2.0.json"),
        crate_dir.join("extensions/tket/quantum-0.2.1.json"),
    ])?;
    let hugr = build_old_hugr(&registry)?;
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
