//! Migrate HUGR extension operations, types, and constants between versions.
//!
//! Use [`Migration::default`] to build the default migration rules. These update
//! legacy TKET quantum and boolean operations, the opaque boolean type, and its constants.
//! GPU `0.1.1` and WASM `0.4.1` operations and handle types are upgraded to
//! `0.2.0` and `0.5.0`, respectively. Module constants retain their serialized payload.
//! To read a serialized HUGR before migrating it, use
//! [`extension_loading::load_outdated_hugr`] to resolve its extensions against the bundled registry.
//! The migrated HUGR is validated before being returned.
//!
//! ```
//! use hugr::Hugr;
//! use tket_migrate::{Migration, extension_loading::load_outdated_hugr};
//!
//! fn load(bytes: &[u8]) -> Result<Hugr, Box<dyn std::error::Error>> {
//!     let hugr = load_outdated_hugr(bytes)?;
//!     Ok(Migration::default().apply(hugr)?)
//! }
//! ```

pub mod extension_loading;
pub mod migration;

/// Default mappings for TKET quantum, boolean, GPU, and WASM extensions.
mod default_maps;
mod error;
/// Define versioned operations, types, and their replacements.
mod update_maps;

pub use error::{ExtensionLookupError, MigrationError, ReplacementError, VersionedElementError};
pub use extension_loading::{MIGRATION_EXTENSION_REGISTRY, migration_extension_registry};
pub use migration::Migration;
pub use update_maps::VersionedElement;

use hugr::Hugr;
use std::io;

/// Upgrades `tket.quantum@0.2.1` operations to `0.3.0` and migrates
/// `tket.bool@0.2.0` operations, types, and constants to their HUGR equivalents.
/// GPU and WASM operations and their `module`, `context`, `func`, and `result` handles
/// migrate from `0.1.1` to `0.2.0` and `0.4.1` to `0.5.0`, respectively.
/// Types inside function and result handles migrate recursively. Module constants
/// retain their serialized payload when their type is upgraded.
///
/// Returns the validated HUGR after resolving extension definitions against the bundled
/// registry combined with the input HUGR's definitions.
#[deprecated(since = "0.1.2", note = "Use Migration::default().apply(hugr) instead")]
pub fn migrate_hugr_default(hugr: Hugr) -> Result<Hugr, MigrationError> {
    Migration::default().apply(hugr)
}

/// Loads a serialized HUGR using the bundled registry and applies [`migrate_hugr_default`].
#[deprecated(
    since = "0.1.2",
    note = "Use `::extension_loading::load_outdated_hugr` and `Migration::default().apply(hugr)` instead"
)]
pub fn migrate_bytes_default(bytes: impl io::BufRead) -> Result<Hugr, MigrationError> {
    let hugr = extension_loading::load_outdated_hugr(bytes)?;
    Migration::default().apply(hugr)
}
