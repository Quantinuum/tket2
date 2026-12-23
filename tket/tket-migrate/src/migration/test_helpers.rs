use super::Migration;
use crate::extension_loading::load_outdated_hugr;
use hugr::{Hugr, HugrView, envelope::EnvelopeConfig, ops::ExtensionOp, package::Package};
use std::error::Error;

/// Migrates a graph directly and after loading it with the bundled definitions.
pub(super) fn migrate_from_hugr_and_bytes(hugr: Hugr) -> Result<[Hugr; 2], Box<dyn Error>> {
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

/// Iterate over the extension operations whose names, versions, or arguments the tests inspect.
pub(super) fn extension_ops(hugr: &Hugr) -> impl Iterator<Item = &ExtensionOp> {
    hugr.nodes()
        .filter_map(|node| hugr.get_optype(node).as_extension_op())
}

// todo: move these 3 function in

pub(super) fn bool_graph() -> Result<Hugr, hugr::envelope::ReadError> {
    Hugr::load(
        include_bytes!("../../tests/fixtures/bool-0.2.0-dataflow.hugr").as_slice(),
        None,
    )
}

pub(super) fn bool_cfg_graph() -> Result<Hugr, hugr::envelope::ReadError> {
    Hugr::load(
        include_bytes!("../../tests/fixtures/bool-0.2.0-control-flow.hugr").as_slice(),
        None,
    )
}

pub(super) fn identity_graph() -> Result<Hugr, hugr::envelope::ReadError> {
    Hugr::load(
        include_bytes!("../../tests/fixtures/identity.hugr").as_slice(),
        None,
    )
}
