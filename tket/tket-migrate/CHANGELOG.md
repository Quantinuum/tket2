# Changelog


## [0.1.1](https://github.com/Quantinuum/tket2/compare/tket-migrate-v0.1.0...tket-migrate-v0.1.1) - 2026-12-17

### New Features

- Rename tket-migrate local registry and publicly export ([#2219](https://github.com/Quantinuum/tket2/pull/2219))

## [0.1.0](https://github.com/Quantinuum/tket2/releases/tag/tket-migrate-v0.1.0) - 2026-12-04

- Migrate an existing `Hugr` with `migrate_hugr_default`, or load and migrate a
  serialized HUGR with `migrate_bytes_default`. The migration upgrades
  `tket.quantum` operations from `0.2.1` to `0.3.0` and replaces `tket.bool` 0.2.0
  types and constants with HUGR booleans.
