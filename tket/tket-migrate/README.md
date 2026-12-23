# tket-migrate

[![crates.io][crates-badge]][crates]
[![API documentation][docs-badge]][docs]
![MSRV][msrv-badge]

Migrate HUGR extension operations, types, and constants between versions.

## Usage

Add the crate to your project.

```sh
cargo add tket-migrate
```

Load a serialized HUGR and save the migrated graph to a new file.

```rust,no_run
use std::{fs::File, io::BufReader};
use tket_migrate::{Migration, extension_loading::load_outdated_hugr};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let input = BufReader::new(File::open("circuit.hugr")?);
    let hugr = load_outdated_hugr(input)?;
    let migrated = Migration::default().apply(hugr)?;
    migrated.store(File::create("migrated.hugr")?, Default::default())?;
    Ok(())
}
```

`load_outdated_hugr` loads a hugr with potentially outdated extension definitions using the bundled registry.
If you already have a `Hugr`, pass it directly to `Migration::default().apply(hugr)`.
`apply` validates the migrated graph before returning it.

See the [changelog] for details.

[crates-badge]: https://img.shields.io/crates/v/tket-migrate
[crates]: https://crates.io/crates/tket-migrate
[docs-badge]: https://img.shields.io/docsrs/tket-migrate
[docs]: https://docs.rs/tket-migrate
[msrv-badge]: https://img.shields.io/crates/msrv/tket-migrate
[changelog]: https://github.com/Quantinuum/tket2/blob/main/tket/tket-migrate/CHANGELOG.md
