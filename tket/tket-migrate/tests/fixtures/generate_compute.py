# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = ["hugr==0.16.0", "tket-exts==0.12.3"]
# ///
# Historical tket-exts exposes type and operation helpers as dynamic attributes.
# mypy: disable-error-code="attr-defined"
"""Regenerate with `uv run --script generate_compute.py`."""

from dataclasses import replace
from pathlib import Path

from hugr import cli
from hugr.build.dfg import Dfg
from hugr.package import Package
from hugr.std.int import INT_T
from hugr.tys import FunctionType
from tket_exts import gpu, wasm

for compute, version in [(gpu, "0.1.1"), (wasm, "0.4.1")]:
    assert str(compute().version) == version
    dfg = Dfg(compute.module, compute.context, INT_T)
    module, context, argument = dfg.inputs()
    function_type = compute.func([INT_T], [INT_T])
    result_type = compute.result([INT_T])
    # Supply concrete signatures, as historical Python helpers leave row
    # variables wrapped in lists when instantiating these operations.
    lookup = replace(
        compute.lookup_by_name("decode", [INT_T], [INT_T]),
        signature=FunctionType([compute.module], [function_type]),
    )
    call = replace(
        compute.call([INT_T], [INT_T]),
        signature=FunctionType([compute.context, function_type, INT_T], [result_type]),
    )
    read_result = replace(
        compute.read_result([INT_T]),
        signature=FunctionType([result_type], [compute.context, INT_T]),
    )
    function = dfg.add(lookup(module))
    result = dfg.add(call(context, function, argument))
    read = dfg.add(read_result(result))
    dfg.add(compute.dispose_context(read[0]))
    dfg.set_outputs(read[1])
    data = Package([dfg.hugr], [compute()]).to_bytes()
    cli.validate(data)
    name = str(compute().name).removeprefix("tket.")
    Path(__file__).with_name(f"{name}-{version}.hugr").write_bytes(data)
