use super::*;
use crate::error::ExtensionLookupError;
use hugr::{
    HugrView,
    extension::{Version, prelude::bool_t},
    ops::OpTrait,
    types::Signature,
};
use std::error::Error;
use tket::passes::{ReplaceTypes, replace_types::NodeTemplate};

fn old_bool(id: &str) -> VersionedElement {
    VersionedElement::new(id.into(), "tket.bool".into(), Version::new(0, 2, 0))
}

#[test]
fn instantiate_operation_and_type_from_registered_extension() -> Result<(), Box<dyn Error>> {
    let operation = old_bool("not").get_instantiated_op()?;
    assert_eq!(operation.unqualified_id(), "not");
    assert_eq!(operation.extension_version(), Version::new(0, 2, 0));
    let ty = old_bool("bool").get_type()?;
    assert_eq!(ty.name(), "bool");
    Ok(())
}

#[test]
fn missing_extension_or_version_is_an_error() {
    for (name, version) in [
        ("test.missing", Version::new(1, 0, 0)),
        ("tket.bool", Version::new(99, 0, 0)),
    ] {
        let op = VersionedElement::new("not".into(), name.into(), version.clone());
        let ty = VersionedElement::new("bool".into(), name.into(), version.clone());
        for (requested, error) in [
            (&op, op.get_instantiated_op().unwrap_err()),
            (&ty, ty.get_type().unwrap_err()),
        ] {
            let VersionedElementError::ExtensionLookup {
                element,
                source:
                    ExtensionLookupError::MissingExtension {
                        name: missing_name,
                        version: missing_version,
                    },
            } = error
            else {
                panic!("Expected MissingExtension for {requested}, got {error:?}");
            };
            assert_eq!(&element, requested);
            assert_eq!(missing_name, name);
            assert_eq!(missing_version, version);
        }
    }
}

#[test]
fn missing_definition_in_existing_extension_is_an_error() {
    let requested = old_bool("nonexistent");
    assert!(matches!(
        requested.get_instantiated_op(),
        Err(VersionedElementError::ExtensionLookup {
            element,
            source: ExtensionLookupError::MissingOperation { name },
        }) if element == requested && name == requested.id
    ));
    assert!(matches!(
        requested.get_type(),
        Err(VersionedElementError::MissingType(element)) if element == requested
    ));
}

#[test]
fn operation_with_required_type_arguments_reports_instantiation_error() {
    let requested = VersionedElement::new(
        "symbolic_angle".into(),
        "tket.quantum".into(),
        Version::new(0, 2, 1),
    );
    assert!(matches!(
        requested.get_instantiated_op(),
        Err(VersionedElementError::ExtensionLookup {
            element,
            source: ExtensionLookupError::InstantiateOperation { name, .. },
        }) if element == requested && name == requested.id
    ));
}

#[test]
fn empty_replacements_use_migrated_boolean_signatures() -> Result<(), Box<dyn Error>> {
    let mut replacer = ReplaceTypes::default();
    replacer.set_replace_type(old_bool("bool").get_type()?, bool_t());
    for name in ["make_opaque", "read"] {
        let operation = old_bool(name).get_instantiated_op()?;
        let template = SimpleTemplate::Empty.get_replace(&operation, &replacer)?;
        let NodeTemplate::LinkedHugr(replacement, _) = template else {
            panic!("Expected a graph replacement for {name}");
        };
        replacement.validate()?;
        assert_eq!(
            replacement
                .entrypoint_optype()
                .dataflow_signature()
                .unwrap()
                .as_ref(),
            &Signature::new_endo([bool_t()]),
            "{name} must become a boolean passthrough"
        );
    }
    Ok(())
}
