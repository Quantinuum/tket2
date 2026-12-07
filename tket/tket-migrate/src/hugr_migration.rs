use std::io;

use crate::{
    default_maps::DEFAULT_MIGRATION,
    error::MigrationError,
    extension_loading::LOCAL_REGISTRY,
    update_maps::{
        ConstMapping, OpMapping, OpReplacementTemplate, TypeMapping, TypeReplacementTemplate,
        VersionedMapping,
    },
};
use hugr::{Hugr, HugrView};
use tket::passes::{ComposablePass, ReplaceTypes};

/// Ordered groups of operation, type, and constant mappings.
pub(crate) struct Migration {
    op_mappings: Vec<OpMapping>,
    type_mappings: Vec<TypeMapping>,
    const_mappings: Vec<ConstMapping>,
}

impl Migration {
    /// Creates an empty migration.
    pub(crate) fn new() -> Self {
        Self {
            op_mappings: Vec::new(),
            type_mappings: Vec::new(),
            const_mappings: Vec::new(),
        }
    }

    /// Adds operation replacements for one source extension version.
    pub(crate) fn add_op_mapping(&mut self, mapping: OpMapping) {
        self.op_mappings.push(mapping);
    }

    /// Adds type replacements for one source extension version.
    pub(crate) fn add_type_mapping(&mut self, mapping: TypeMapping) {
        self.type_mappings.push(mapping);
    }

    /// Adds constant converters for one source extension version.
    pub(crate) fn add_const_mapping(&mut self, mapping: ConstMapping) {
        self.const_mappings.push(mapping);
    }

    /// Applies the rules in one pass and returns the validated HUGR.
    ///
    /// All type replacements are registered before operation templates are built.
    fn apply(&self, mut hugr: Hugr) -> Result<Hugr, MigrationError> {
        // Retain the input definitions before replacements update the graph's registry.
        let mut registry = LOCAL_REGISTRY.clone();
        registry.extend(hugr.extensions());
        let mut replacer = ReplaceTypes::new_with_version_matching(true);

        for (old_type, new_type) in self.type_mappings.iter().flat_map(VersionedMapping::iter) {
            match new_type {
                TypeReplacementTemplate::Simple(ty) => {
                    replacer.set_replace_type(old_type.get_type()?, ty.clone());
                }
                TypeReplacementTemplate::Parametrized(replacement) => {
                    let replacement = replacement.clone();
                    replacer.set_replace_parametrized_type(old_type.get_type_def()?, move |args| {
                        replacement(args)
                    });
                }
            }
        }

        for (old_element, replacement_template) in
            self.op_mappings.iter().flat_map(VersionedMapping::iter)
        {
            match replacement_template {
                OpReplacementTemplate::Simple(replacement) => {
                    let old_op = old_element.get_instantiated_op()?;
                    replacer.set_replace_op(&old_op, replacement.get_replace(&old_op, &replacer)?);
                }
                OpReplacementTemplate::Parametrized(par_replacement) => {
                    let replacement = par_replacement.clone();
                    replacer.set_replace_parametrized_op(old_element.get_op()?, move |args, rt| {
                        replacement(args, rt)
                    });
                }
            }
        }

        for (source, converter) in self.const_mappings.iter().flat_map(VersionedMapping::iter) {
            replacer.replace_consts(source.get_type()?, *converter);
        }

        replacer.run(&mut hugr)?;
        hugr.resolve_extension_defs(&registry).unwrap();
        hugr.validate()?;

        Ok(hugr)
    }
}

/// Upgrades `tket.quantum@0.2.1` operations to `0.3.0` and migrates
/// `tket.bool@0.2.0` operations, types, and constants to their HUGR equivalents.
/// GPU and WASM operations and their `module`, `context`, `func`, and `result` handles
/// migrate from `0.1.1` to `0.2.0` and `0.4.1` to `0.5.0`, respectively.
/// Types inside function and result handles migrate recursively. Module constants
/// retain their serialized payload when their type is upgraded.
///
/// Returns the validated HUGR after resolving extension definitions against the bundled
/// registry combined with the input HUGR's definitions.
pub fn migrate_hugr_default(hugr: Hugr) -> Result<Hugr, MigrationError> {
    DEFAULT_MIGRATION.apply(hugr)
}

/// Loads a serialized HUGR using the bundled registry and applies [`migrate_hugr_default`].
pub fn migrate_bytes_default(bytes: impl io::BufRead) -> Result<Hugr, MigrationError> {
    let hugr = Hugr::load(bytes, Some(&LOCAL_REGISTRY))?;
    migrate_hugr_default(hugr)
}

#[cfg(test)]
#[path = "../tests/fixtures/hugr_migration.rs"]
mod tests;
