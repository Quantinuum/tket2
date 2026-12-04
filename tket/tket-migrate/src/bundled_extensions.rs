//! Extension snapshots used by the migration registry and the version table.
//!
//! # Updating the bundled extensions
//!
//! Run `just tket/gen-extensions` from the repository root to write versioned
//! snapshots into `tket/tket-migrate/extensions`. Add new snapshots to the list
//! below, with the latest version first. Keep older snapshots needed to load or
//! migrate existing HUGRs. When changing the versions a rule migrates between,
//! update its version lookups in `default_maps.rs` as well.
//!
//! The extension name determines the snapshot path. For example, the
//! `tket.qsystem.sol` entry at `0.6.0` uses `tket/qsystem/sol-0.6.0.json` under
//! the snapshot directory. The list supplies the registry's snapshots and the
//! crate docs' version table.

self::bundle_extensions! {
    (TKET1) => "0.2.0";
    (tket.argument) => "0.1.0";
    (tket.bool) => "0.2.0";
    (tket.cell) => "0.1.0";
    (tket.debug) => "0.2.0";
    (tket.futures) => "0.2.0";
    (tket.global_phase) => "0.1.0";
    (tket.globals) => "0.1.0";
    (tket.gpu) => "0.2.0";
    (tket.guppy) => "0.2.0";
    (tket.measurement) => "0.1.0";
    (tket.modifier) => "0.1.0";
    (tket.pauli_exp) => "0.1.0";
    (tket.qsystem) => "0.6.0";
    (tket.qsystem.helios) => "0.6.0";
    (tket.qsystem.random) => "0.2.1";
    (tket.qsystem.sol) => "0.6.0";
    (tket.qsystem.utils) => "0.3.0";
    (tket.quantum) => "0.3.0", "0.2.1";
    (tket.result) => "0.2.0";
    (tket.rotation) => "0.2.0";
    (tket.wasm) => "0.5.0";
}

/// Joins the extension name components for a snapshot path or a documentation row.
macro_rules! join_extension_name {
    (($root:ident $(.$segment:ident)*), $separator:literal) => {
        concat!(stringify!($root) $(, $separator, stringify!($segment))*)
    };
}
pub(crate) use join_extension_name;

/// Bundles each extension's latest snapshot followed by any older versions.
macro_rules! bundle_extensions {
    ($($name:tt => $latest:literal $(, $first_older:literal $(, $older:literal)*)?;)*) => {
        pub(crate) const BUNDLED_EXTENSIONS: &[&str] = &[
            $(
                bundle_extensions!(@snapshot $name, $latest),
                $(
                    bundle_extensions!(@snapshot $name, $first_older),
                    $(bundle_extensions!(@snapshot $name, $older),)*
                )?
            )*
        ];

        /// Returns a markdown table of the bundled extension versions, in rustdoc format.
        macro_rules! extension_version_table {
            () => {
                concat!(
                    "| Extension | Latest version | Older bundled versions |\n",
                    "| --- | --- | --- |\n",
                    $(
                        "| `", $crate::bundled_extensions::join_extension_name!($name, "."),
                        "` | `", $latest, "` |",
                        $(
                            " `", $first_older, "`",
                            $(", `", $older, "`",)*
                        )?
                        " |\n",
                    )*
                )
            };
        }
        pub(crate) use extension_version_table;
    };
    (@snapshot $name:tt, $version:literal) => {
        include_str!(concat!(
            "../extensions/", join_extension_name!($name, "/"), "-", $version, ".json"
        ))
    };
}
// Allow the editable list to invoke the macro above its definition.
use bundle_extensions;
