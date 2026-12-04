//! Load local extension definitions for migration.

use std::{ops::Deref, sync::LazyLock};

use hugr::{
    Extension,
    extension::{ExtensionRegistry, OpDef, Version},
    ops::ExtensionOp,
};

use crate::{bundled_extensions::BUNDLED_EXTENSIONS, error::ExtensionLookupError};

/// Registry containing local extensions for migration.
pub(crate) static LOCAL_REGISTRY: LazyLock<ExtensionRegistry> = LazyLock::new(local_registry);

/// Looks up a bundled extension by name and exact version.
pub(crate) fn get_extension(
    name: &str,
    version: &Version,
) -> Result<&'static Extension, ExtensionLookupError> {
    LOCAL_REGISTRY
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
///
/// # Panics
///
/// Panics if a bundled extension is not valid JSON, or if the bundled
/// extensions cannot be resolved.
fn local_registry() -> ExtensionRegistry {
    let legacy_extensions = BUNDLED_EXTENSIONS
        .iter()
        .map(|json| {
            serde_json::from_str::<Extension>(json)
                .expect("Bundled extension declarations must be valid JSON")
        })
        .collect::<Vec<_>>();

    let mut registry = tket::extension::REGISTRY.clone();

    let legacy_registry =
        ExtensionRegistry::new_with_extension_resolution(legacy_extensions, &(&registry).into())
            .expect("Bundled migration extensions must resolve");

    registry.extend(legacy_registry);
    registry
}
