use hugr::Hugr;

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
