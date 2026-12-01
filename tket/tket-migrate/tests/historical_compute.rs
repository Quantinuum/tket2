//! Migration of graphs emitted by the historical Python extension libraries.

use hugr::{HugrView, extension::Version};

#[test]
fn migrate_historical_compute_graphs() {
    for (bytes, name, version) in [
        (
            include_bytes!("fixtures/gpu-0.1.1.hugr").as_slice(),
            "tket.gpu",
            Version::new(0, 2, 0),
        ),
        (
            include_bytes!("fixtures/wasm-0.4.1.hugr").as_slice(),
            "tket.wasm",
            Version::new(0, 5, 0),
        ),
    ] {
        let hugr = tket_migrate::migrate_bytes_default(bytes).unwrap();
        hugr.validate().unwrap();
        let operations = hugr
            .nodes()
            .filter_map(|node| hugr.get_optype(node).as_extension_op())
            .collect::<Vec<_>>();
        assert_eq!(operations.len(), 4);
        let mut names = Vec::new();
        for operation in operations {
            assert_eq!(operation.extension_id().to_string(), name);
            assert_eq!(operation.extension_version(), version);
            names.push(operation.unqualified_id());
        }
        names.sort_unstable();
        assert_eq!(
            names,
            ["call", "dispose_context", "lookup_by_name", "read_result"]
        );

        let [input, output] = hugr.get_io(hugr.entrypoint()).unwrap();
        let (read, port) = hugr.single_linked_output(output, 0).unwrap();
        assert_eq!(port, 1.into());
        let (call, _) = hugr.single_linked_output(read, 0).unwrap();
        let (lookup, _) = hugr.single_linked_output(call, 1).unwrap();
        assert_eq!(
            hugr.single_linked_output(lookup, 0),
            Some((input, 0.into()))
        );
        assert_eq!(hugr.single_linked_output(call, 0), Some((input, 1.into())));
        assert_eq!(hugr.single_linked_output(call, 2), Some((input, 2.into())));
        assert_eq!(
            hugr.get_optype(read)
                .as_extension_op()
                .unwrap()
                .unqualified_id(),
            "read_result"
        );
        assert_eq!(
            hugr.get_optype(call)
                .as_extension_op()
                .unwrap()
                .unqualified_id(),
            "call"
        );
        let lookup = hugr.get_optype(lookup).as_extension_op().unwrap();
        assert_eq!(lookup.unqualified_id(), "lookup_by_name");
        assert_eq!(lookup.args()[0], "decode".into());
    }
}
