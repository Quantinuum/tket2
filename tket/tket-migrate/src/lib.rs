//! Migrate HUGR extension operations, types, and constants between versions.
//!
//! Use [`migrate_hugr_default`] to migrate an existing HUGR, or
//! [`migrate_bytes_default`] to load and migrate a serialized HUGR. The
//! migrated HUGR is validated before being returned.
//!
//! ```
//! use hugr::Hugr;
//! use tket_migrate::migrate_bytes_default;
//!
//! fn load(bytes: &[u8]) -> Result<Hugr, Box<dyn std::error::Error>> {
//!     Ok(migrate_bytes_default(bytes)?)
//! }
//! ```
//!
//! # Supported extension versions
//!
//! The table lists the latest bundled versions for each extension, and older
//! versions that may be upgraded to the latest. The migration registry keeps
//! the newest version in each semver-compatible group and includes the standard
//! HUGR extensions from [`STD_REG`].
//!
//! [`STD_REG`]:
//!     https://docs.rs/hugr-core/latest/hugr_core/std_extensions/static.STD_REG.html
//!
#![doc = bundled_extensions::extension_version_table!()]

mod bundled_extensions;

/// Default mappings for TKET quantum operations and legacy boolean operations, types, and constants.
mod default_maps;
mod error;
mod extension_loading;
/// Apply extension migrations to a HUGR.
mod hugr_migration;
/// Define versioned operations, types, and their replacements.
mod update_maps;

pub use error::{ExtensionLookupError, MigrationError, ReplacementError, VersionedElementError};
pub use hugr_migration::{migrate_bytes_default, migrate_hugr_default};
pub use update_maps::VersionedElement;
