//! Definition of the extension migration framework.
//!
//! [Migration]s can be run on loaded hugrs to update old ops, types, and const
//! definitions to newer extension versions.

use std::mem;

use crate::{
    error::MigrationError,
    extension_loading::MIGRATION_EXTENSION_REGISTRY,
    update_maps::{
        ConstMapping, OpMapping, OpReplacementTemplate, TypeMapping, TypeReplacementTemplate,
        VersionedMapping,
    },
};
use hugr::package::Package;
use hugr::{Hugr, HugrView};
use tket::passes::{ComposablePass, ReplaceTypes};

#[cfg(test)]
#[path = "../tests/fixtures/hugr_migration.rs"]
mod tests;

/// Migration tool for Hugrs and Packages.
///
/// Contains groups of operation, type, and constant mapping definitions.
pub struct Migration {
    op_mappings: Vec<OpMapping>,
    type_mappings: Vec<TypeMapping>,
    const_mappings: Vec<ConstMapping>,
}

impl Migration {
    /// Creates an empty migration, with no operation, type, or constant mappings.
    ///
    /// See [`Migration::new`] for a migration with the default bundled rules.
    pub(crate) fn new_empty() -> Self {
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

    /// Applies the migration rules in one pass and returns the validated HUGR.
    ///
    /// All type replacements are registered before operation templates are built.
    pub fn apply(&self, mut hugr: Hugr) -> Result<Hugr, MigrationError> {
        // Retain the input definitions before replacements update the graph's registry.
        let mut registry = MIGRATION_EXTENSION_REGISTRY.clone();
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

    /// Applies the migration rules in one pass to all the hugrs contained in a package.
    ///
    /// The HUGRs are validated after applying the migration rules.
    //
    // TODO: Should we update the bundled extension definitions as well?
    // We may want extension-specific migrations to declare that.
    pub fn apply_pkg(&self, mut package: Package) -> Result<Package, MigrationError> {
        for module in &mut package.modules {
            let hugr = mem::take(module);
            *module = self.apply(hugr)?;
        }
        Ok(package)
    }
}

impl Default for Migration {
    fn default() -> Self {
        Migration::new()
    }
}
