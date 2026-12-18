//! Load local extension definitions for migration.

use std::{io, ops::Deref, sync::LazyLock};

use hugr::{
    Extension, Hugr,
    extension::{ExtensionRegistry, OpDef, Version},
    ops::ExtensionOp,
    package::Package,
};

use crate::error::ExtensionLookupError;

/// Registry containing local extensions for migration.
pub static MIGRATION_EXTENSION_REGISTRY: LazyLock<ExtensionRegistry> =
    LazyLock::new(migration_extension_registry);

/// Looks up a bundled extension by name and exact version.
pub(crate) fn get_extension(
    name: &str,
    version: &Version,
) -> Result<&'static Extension, ExtensionLookupError> {
    MIGRATION_EXTENSION_REGISTRY
        .get_exact(name, version)
        .map(AsRef::as_ref)
        .ok_or_else(|| ExtensionLookupError::MissingExtension {
            name: name.to_owned(),
            version: version.clone(),
        })
}

/// Gets an opdef by name from an extension, returns error if missing.
pub(crate) fn get_opdef_by_name<'a>(
    name: &str,
    ext: &'a Extension,
) -> Result<&'a OpDef, ExtensionLookupError> {
    let arc_op = ext
        .get_op(name)
        .ok_or_else(|| ExtensionLookupError::MissingOperation { name: name.into() })?;

    Ok(arc_op.deref())
}

/// Instantiates a named extension operation that takes no type arguments.
pub(crate) fn get_extension_op_by_name(
    name: &str,
    ext: &Extension,
) -> Result<ExtensionOp, ExtensionLookupError> {
    ExtensionOp::new(
        ext.get_op(name)
            .cloned()
            .ok_or_else(|| ExtensionLookupError::MissingOperation { name: name.into() })?,
        [],
    )
    .map_err(|source| ExtensionLookupError::InstantiateOperation {
        name: name.into(),
        source,
    })
}

/// Builds the extension registry used for migration.
///
/// The registry starts from the standard HUGR extensions and is extended with
/// the legacy extension definitions bundled in the `extensions` directory.
/// The bundled definitions are resolved against the standard registry.
pub fn migration_extension_registry() -> ExtensionRegistry {
    let legacy_extensions = [
        include_str!("../extensions/TKET1-0.2.0.json"),
        include_str!("../extensions/tket/argument-0.1.0.json"),
        include_str!("../extensions/tket/bool-0.2.0.json"),
        include_str!("../extensions/tket/debug-0.2.0.json"),
        include_str!("../extensions/tket/futures-0.2.0.json"),
        include_str!("../extensions/tket/global_phase-0.1.0.json"),
        include_str!("../extensions/tket/globals-0.1.0.json"),
        include_str!("../extensions/tket/gpu-0.2.0.json"),
        include_str!("../extensions/tket/guppy-0.2.0.json"),
        include_str!("../extensions/tket/measurement-0.1.0.json"),
        include_str!("../extensions/tket/modifier-0.1.0.json"),
        include_str!("../extensions/tket/pauli_exp-0.1.0.json"),
        include_str!("../extensions/tket/qsystem-0.6.0.json"),
        include_str!("../extensions/tket/qsystem/helios-0.6.0.json"),
        include_str!("../extensions/tket/qsystem/random-0.2.1.json"),
        include_str!("../extensions/tket/qsystem/sol-0.6.0.json"),
        include_str!("../extensions/tket/qsystem/utils-0.3.0.json"),
        include_str!("../extensions/tket/quantum-0.2.1.json"),
        include_str!("../extensions/tket/quantum-0.3.0.json"),
        include_str!("../extensions/tket/result-0.2.0.json"),
        include_str!("../extensions/tket/rotation-0.2.0.json"),
        include_str!("../extensions/tket/wasm-0.5.0.json"),
    ]
    .map(|json| {
        serde_json::from_str::<Extension>(json)
            .expect("Bundled extension declarations must be valid JSON")
    });

    // Legacy compute signatures refer to their own handles without version tags.
    // Resolve them here so a legacy operation expects handles of its own version.
    let compute_extensions = [
        include_str!("../extensions/tket/gpu-0.1.1.json"),
        include_str!("../extensions/tket/wasm-0.4.1.json"),
    ]
    .map(|json| {
        let mut declaration: serde_json::Value =
            serde_json::from_str(json).expect("Bundled extension declarations must be valid JSON");
        normalize_legacy_compute_rows(&mut declaration);
        serde_json::from_value::<Extension>(declaration)
            .expect("Bundled extension declarations must be valid JSON")
    });
    let compute_registry = ExtensionRegistry::new_with_extension_resolution(
        compute_extensions,
        &(&*hugr::std_extensions::STD_REG).into(),
    )
    .expect("Legacy GPU and WASM handles must resolve to their own extension versions");

    let mut registry = tket::extension::REGISTRY.clone();
    registry.extend(compute_registry);

    let legacy_registry =
        ExtensionRegistry::new_with_extension_resolution(legacy_extensions, &(&registry).into())
            .expect("Bundled migration extensions must resolve");

    registry.extend(legacy_registry);
    registry
}

/// Before HUGR's type-term unification, a list containing a row variable meant
/// the row itself. Translate that encoding in the original compute snapshots;
/// current HUGR would otherwise interpret it as a nested list.
/// The bundled GPU and WASM snapshots are unchanged from the parent of
/// see PR:  https://github.com/Quantinuum/tket2/pull/1580/.
fn normalize_legacy_compute_rows(value: &mut serde_json::Value) {
    use serde_json::Value;

    if value["tya"] == "List"
        && let Some(elements) = value["elems"].as_array()
        && let [variable] = elements.as_slice()
        && variable["tya"] == "Variable"
        && variable["cached_decl"]["tp"] == "List"
    {
        *value = variable.clone();
    }
    match value {
        Value::Object(object) => object.values_mut().for_each(normalize_legacy_compute_rows),
        Value::Array(array) => array.iter_mut().for_each(normalize_legacy_compute_rows),
        _ => {}
    }
}

/// Load a serialized HUGR using the bundled [MIGRATION_EXTENSION_REGISTRY].
///
/// Use [`crate::migration::Migration::apply`] to migrate the loaded HUGR.
pub fn load_outdated_hugr(bytes: impl io::BufRead) -> Result<Hugr, hugr::envelope::ReadError> {
    Hugr::load(bytes, Some(&MIGRATION_EXTENSION_REGISTRY))
}

/// Load a serialized package using the bundled [MIGRATION_EXTENSION_REGISTRY].
///
/// Use [`crate::migration::Migration::apply_pkg`] to migrate the loaded package.
pub fn load_outdated_package(
    bytes: impl io::BufRead,
) -> Result<Package, hugr::envelope::ReadError> {
    Package::load(bytes, Some(&MIGRATION_EXTENSION_REGISTRY))
}
