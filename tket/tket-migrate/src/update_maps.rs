use hugr::extension::{OpDef, TypeDef};
use hugr::types::{CustomType, TypeArg};
use hugr::{
    builder::{DFGBuilder, Dataflow, DataflowHugr},
    extension::Version,
    ops::{DataflowOpTrait, ExtensionOp, Value, constant::OpaqueValue},
    types::{Transformable, Type},
};
use std::{collections::BTreeMap, fmt, sync::Arc};
use tket::passes::{
    ReplaceTypes,
    replace_types::{NodeTemplate, ReplaceTypesError},
};

use crate::error::{ReplacementError, VersionedElementError};
use crate::extension_loading::{get_extension, get_extension_op_by_name, get_opdef_by_name};

#[cfg(test)]
mod test;

/// Identifies an operation or type by name, extension, and version.
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct VersionedElement {
    id: String,
    extension_id: String,
    version: Version,
}

impl VersionedElement {
    /// Identifies an operation or type within a specific extension version.
    fn new(id: String, extension_id: String, version: Version) -> Self {
        Self {
            id,
            extension_id,
            version,
        }
    }

    /// Instantiates the extension operation from the local registry.
    ///
    /// Returns an error when the extension or definition is missing or cannot be instantiated.
    pub(crate) fn get_instantiated_op(&self) -> Result<ExtensionOp, VersionedElementError> {
        get_extension(&self.extension_id, &self.version)
            .and_then(|extension| get_extension_op_by_name(&self.id, extension))
            .map_err(|source| VersionedElementError::ExtensionLookup {
                element: self.clone(),
                source,
            })
    }

    /// Looks up the operation definition for this extension version.
    pub(crate) fn get_op(&self) -> Result<&OpDef, VersionedElementError> {
        get_extension(&self.extension_id, &self.version)
            .and_then(|extension| get_opdef_by_name(&self.id, extension))
            .map_err(|source| VersionedElementError::ExtensionLookup {
                element: self.clone(),
                source,
            })
    }

    /// Returns an error when the extension or type definition is missing or cannot be instantiated.
    pub(crate) fn get_type(&self) -> Result<CustomType, VersionedElementError> {
        self.get_type_def()?.instantiate([]).map_err(|source| {
            VersionedElementError::InstantiateType {
                element: self.clone(),
                source,
            }
        })
    }

    /// Looks up the type definition for this extension version.
    pub(crate) fn get_type_def(&self) -> Result<&'static TypeDef, VersionedElementError> {
        let extension = get_extension(&self.extension_id, &self.version).map_err(|source| {
            VersionedElementError::ExtensionLookup {
                element: self.clone(),
                source,
            }
        })?;
        extension
            .get_type(self.id.as_str())
            .ok_or_else(|| VersionedElementError::MissingType(self.clone()))
    }
}

impl fmt::Display for VersionedElement {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} in {}@{}", self.id, self.extension_id, self.version)
    }
}

/// Callback that builds the replacement op given the TypeArgs.
type ParametrizedTemplate = Arc<
    dyn Fn(&[TypeArg], &ReplaceTypes) -> Result<Option<NodeTemplate>, ReplaceTypesError>
        + Send
        + Sync,
>;

/// Describes how to replace a source operation.
#[derive(Clone)]
pub(crate) enum OpReplacementTemplate {
    /// A replacement template for a non-parametrized operation.
    Simple(SimpleTemplate),
    /// A replacement template for a parametrized operation.
    Parametrized(ParametrizedTemplate),
}

/// A replacement for a non-parametrized operation.
#[derive(Clone, Debug)]
pub(crate) enum SimpleTemplate {
    /// An empty replacement template. States that the target should be removed.
    // TODO: So far we can remove only non-parametrized ops
    Empty,
    /// The recipe for creating the replacement.
    TemplateInstance(NodeTemplate),
}

impl SimpleTemplate {
    /// Builds the replacement template.
    pub(crate) fn get_replace(
        &self,
        old_op: &ExtensionOp,
        replacer: &ReplaceTypes,
    ) -> Result<NodeTemplate, ReplacementError> {
        match self {
            SimpleTemplate::TemplateInstance(template) => Ok(template.clone()),
            SimpleTemplate::Empty => {
                // A passthrough must use the migrated types on both sides.
                let mut signature = old_op.signature().into_owned();
                signature.transform(replacer)?;
                let builder = DFGBuilder::new(signature)?;
                let wires = builder.input_wires();
                Ok(NodeTemplate::linked_hugr(
                    builder.finish_hugr_with_outputs(wires)?,
                ))
            }
        }
    }
}

/// Maps operation names to their replacements.
pub(crate) type OpMapping = VersionedMapping<OpReplacementTemplate>;

/// Maps type names to their replacement types.
pub(crate) type TypeMapping = VersionedMapping<TypeReplacementTemplate>;

/// Builds a replacement type from already-migrated type arguments.
type ParametrizedTypeTemplate = Arc<dyn Fn(&[TypeArg]) -> Option<Type> + Send + Sync>;

/// A concrete replacement type or a callback preserving type parameters.
pub(crate) enum TypeReplacementTemplate {
    Simple(Type),
    Parametrized(ParametrizedTypeTemplate),
}

/// Maps source type names to converters for constants of those types.
pub(crate) type ConstMapping = VersionedMapping<ConstConverter>;

/// Converts an opaque value and can use the active pass to migrate its contents.
type ConstConverter = fn(&OpaqueValue, &ReplaceTypes) -> Result<Value, ReplaceTypesError>;

/// Replacements for named elements of one source extension version.
///
/// # Fields
///
/// - `extension_id` identifies the extension that defines the source operations or types.
/// - `version` specifies the source version of that extension.
/// - `map` associates each [`VersionedElement`] with its operation replacement,
///   replacement type, or constant converter.
#[derive(Debug)]
pub(crate) struct VersionedMapping<R> {
    extension_id: String,
    version: Version,
    map: BTreeMap<VersionedElement, R>,
}

impl<R> VersionedMapping<R> {
    /// Creates an empty mapping for the given extension version.
    pub(crate) fn new(extension_id: String, version: Version) -> Self {
        Self {
            extension_id,
            version,
            map: BTreeMap::new(),
        }
    }

    /// Adds or overwrites the replacement for a named element.
    pub(crate) fn insert(&mut self, name: impl Into<String>, replacement: R) {
        let source =
            VersionedElement::new(name.into(), self.extension_id.clone(), self.version.clone());
        self.map.insert(source, replacement);
    }

    /// Adds multiple replacements at once.
    pub(crate) fn insert_all(&mut self, entries: Vec<(impl Into<String>, R)>) {
        for (name, replacement) in entries {
            self.insert(name, replacement);
        }
    }

    /// Iterates over versioned source elements and their replacements.
    pub(crate) fn iter(&self) -> impl Iterator<Item = (&VersionedElement, &R)> {
        self.map.iter()
    }
}
