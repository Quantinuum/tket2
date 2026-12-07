# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = ["hugr==0.16.0"]
# ///
"""Generate migration fixtures with hugr 0.16.0 and the bundled TKET JSON.

The Boolean fixtures cover dataflow, control flow, a custom operation, and
identity. The quantum fixtures cover operation replacements, symbolic rotation,
and measurement. The GPU 0.1.1 and WASM 0.4.1 graphs call ``decode``, read its
result, dispose of the context, and return handles from get_context and lookup_by_id.
Their handle fixtures exercise a legacy context input and nested handles on a passthrough wire.
Their module-constant fixtures load the serialized module and return it.
"""

from pathlib import Path

from hugr import cli, ops, tys, val
from hugr.build import Dfg, Function, Module
from hugr.ext import Extension, OpDef, OpDefSig
from hugr.hugr import Hugr
from hugr.package import Package
from hugr.std.int import INT_T
from hugr.std.logic import Not
from semver import Version


def load_extension(name: str, version: str) -> Extension:
    """Load a versioned TKET definition from the migration crate's snapshots."""
    snapshots = Path(__file__).resolve().parents[2] / "extensions" / "tket"
    path = snapshots / f"{name}-{version}.json"
    extension = Extension.from_json(path.read_text(encoding="utf-8"))
    assert extension.name == f"tket.{name}" and str(extension.version) == version, path
    return extension


def write_fixture(name: str, graph: Hugr, *extensions: Extension) -> None:
    data = Package([graph], list(extensions)).to_str()
    cli.validate(data.encode("utf-8"))
    Path(__file__).with_name(f"{name}.hugr").write_text(data, encoding="utf-8")


def add_operation_function(module: Module, op: ops.ExtOp) -> None:
    """Give each operation its own function with the same inputs and outputs."""
    sig = op.outer_signature()
    function = module.define_function(op.op_def().name, sig.input, sig.output)
    outputs = function.add(op(*function.inputs()))
    function.set_outputs(*outputs)


def generate_boolean_graphs() -> None:
    boolean = load_extension("bool", "0.2.0")
    bool_type = boolean.get_type("bool").instantiate([])
    ops = {name: op.instantiate() for name, op in boolean.operations.items()}

    # Exercise migration of every legacy Boolean logic operation and a loaded
    # ConstBool(true) on the same dataflow path, from make_opaque through read.
    dfg = Dfg(*[tys.Bool] * 5)
    a, b, c, d, e = [dfg.add_op(ops["make_opaque"], wire) for wire in dfg.inputs()]
    value = dfg.add_op(ops["not"], a)
    for name, wire in [("and", b), ("eq", c), ("or", d), ("xor", e)]:
        value = dfg.add_op(ops[name], value, wire)
    truth = dfg.load(val.Extension("ConstBool", bool_type, True))
    value = dfg.add_op(ops["and"], value, truth)
    dfg.set_outputs(dfg.add_op(ops["read"], value))
    write_fixture("bool-0.2.0-dataflow", dfg.hugr, boolean)

    # Carry a legacy Boolean through two CFGs. Each contains a nested dataflow
    # graph so migration must update the types across the container boundaries.
    function = Function("bool_cfg", [bool_type])
    (cfg_input,) = function.inputs()
    for _ in range(2):
        cfg = function.add_cfg(cfg_input)
        block = cfg.add_entry()
        nested = block.add_nested(*block.inputs())
        nested.set_outputs(nested.add_op(ops["not"], *nested.inputs()))
        block.set_single_succ_outputs(nested[0])
        cfg.branch_exit(block[0])
        cfg_input = cfg[0]
    function.set_outputs(cfg_input)
    write_fixture("bool-0.2.0-control-flow", function.hugr, boolean)

    # Only this package defines custom.identity. It must survive migration of
    # the legacy Boolean conversions feeding it.
    custom = Extension("custom", Version(0, 1, 0))
    identity = custom.add_op_def(
        OpDef("identity", OpDefSig(tys.FunctionType([tys.Bool], [tys.Bool])))
    )
    dfg = Dfg(tys.Bool)
    value = dfg.add_op(ops["make_opaque"], *dfg.inputs())
    value = dfg.add_op(ops["read"], value)
    dfg.set_outputs(dfg.add(identity.instantiate()(value)))
    write_fixture("bool-0.2.0-custom", dfg.hugr, boolean, custom)

    # Use the same identity graph as the replacement for logic.Not and as
    # an input with no matching operation, to check the unused rule has no effect.
    dfg = Dfg(tys.Bool)
    dfg.set_outputs(*dfg.inputs())
    write_fixture("identity", dfg.hugr)


def generate_quantum_graphs() -> None:
    quantum = load_extension("quantum", "0.2.1")
    rotation = load_extension("rotation", "0.2.0")
    boolean = load_extension("bool", "0.2.0")
    quantum_extensions = [quantum, rotation, boolean]
    # H feeds the qubit input of Rz and symbolic_angle feeds its angle input.
    # The test follows both wires and checks the expression after migration.
    angle = quantum.get_op("symbolic_angle").instantiate(
        [tys.StringArg("theta + pi/4")],
        tys.FunctionType([], [rotation.get_type("rotation").instantiate([])]),
    )
    h_gate = quantum.get_op("H").instantiate()
    dfg = Dfg(tys.Qubit)
    h = dfg.add_op(h_gate, *dfg.inputs())
    dfg.set_outputs(
        dfg.add_op(quantum.get_op("Rz").instantiate(), h, dfg.add_op(angle))
    )
    write_fixture("quantum-0.2.1-symbolic-rotation", dfg.hugr, *quantum_extensions)

    # Consume the legacy measurement as a Boolean so the test exercises both
    # the MeasureFree upgrade and the introduction of tket.measurement.Read.
    dfg = Dfg()
    qubit = dfg.add_op(quantum.get_op("QAlloc").instantiate())
    qubit = dfg.add_op(h_gate, qubit)
    result = dfg.add_op(quantum.get_op("MeasureFree").instantiate(), qubit)
    dfg.add(Not(dfg.add_op(boolean.get_op("read").instantiate(), result)))
    dfg.set_outputs()
    write_fixture("quantum-0.2.1-measurement", dfg.hugr, *quantum_extensions)

    # One function per operation lets the test compare its arguments and
    # the function signature before and after migration.
    module = Module()
    for name, definition in quantum.operations.items():
        # The measurement fixture covers the compound replacement for MeasureFree.
        if name != "MeasureFree":
            add_operation_function(
                module, angle if name == "symbolic_angle" else definition.instantiate()
            )
    write_fixture("quantum-0.2.1-operations", module.hugr, *quantum_extensions)


def generate_historical_compute(name: str, version: str) -> None:
    compute = load_extension(name, version)
    # Trace the "decode" lookup, integer argument, and returned result through
    # one connected call using the legacy GPU or WASM definitions.
    module_type = compute.get_type("module").instantiate([])
    context_type = compute.get_type("context").instantiate([])
    dfg = Dfg(module_type, context_type, INT_T, tys.USize())
    module_input, context, argument, device = dfg.inputs()
    row_arg = tys.ListArg([tys.TypeTypeArg(INT_T)])
    function_type = compute.get_type("func").instantiate([row_arg, row_arg])
    result_type = compute.get_type("result").instantiate([row_arg])
    lookup_sig = tys.FunctionType([module_type], [function_type])
    lookup = compute.get_op("lookup_by_name").instantiate(
        [tys.StringArg("decode"), row_arg, row_arg], lookup_sig
    )
    call = compute.get_op("call").instantiate(
        [row_arg, row_arg],
        tys.FunctionType([context_type, function_type, INT_T], [result_type]),
    )
    read_result = compute.get_op("read_result").instantiate(
        [row_arg], tys.FunctionType([result_type], [context_type, INT_T])
    )
    handle = dfg.add(lookup(module_input))
    result = dfg.add(call(context, handle, argument))
    read = dfg.add(read_result(result))
    dfg.add_op(compute.get_op("dispose_context").instantiate(), read[0])
    # Return both handles so the test can inspect the migrated Option<context>
    # and func types, as well as the numeric ID used for the second lookup.
    optional_context = dfg.add_op(compute.get_op("get_context").instantiate(), device)
    lookup_by_id = compute.get_op("lookup_by_id").instantiate(
        [tys.BoundedNatArg(42), row_arg, row_arg], lookup_sig
    )
    dfg.set_outputs(read[1], optional_context, dfg.add(lookup_by_id(module_input)))
    write_fixture(f"{name}-{version}", dfg.hugr, compute)

    # Dispose of a legacy context and pass a result containing a function
    # handle straight through, so its type must migrate independently of any op.
    inputs = tys.ListArg([tys.TypeTypeArg(module_type)])
    outputs = tys.ListArg([tys.TypeTypeArg(context_type)])
    passthrough_func = compute.get_type("func").instantiate([inputs, outputs])
    nested = compute.get_type("result").instantiate(
        [tys.ListArg([tys.TypeTypeArg(passthrough_func)])]
    )
    dfg = Dfg(context_type, nested)
    context, passthrough = dfg.inputs()
    dfg.add_op(compute.get_op("dispose_context").instantiate(), context)
    dfg.set_outputs(passthrough)
    write_fixture(f"{name}-{version}-handles", dfg.hugr, compute)

    # Const and LoadConstant must agree on the migrated module type while the
    # serialized filenames, including the GPU configuration, retain their values.
    if name == "gpu":
        module = val.Extension(
            "ConstGpuModule",
            module_type,
            {"module_filename": "decode.ptx", "config_filename": "decode.json"},
        )
    else:
        module = val.Extension(
            "ConstWasmModule", module_type, {"module_filename": "decode.wasm"}
        )
    dfg = Dfg()
    dfg.set_outputs(dfg.load(module))
    write_fixture(f"{name}-{version}-module-constant", dfg.hugr, compute)


def generate_historical_compute_fixtures() -> None:
    generate_historical_compute("gpu", "0.1.1")
    generate_historical_compute("wasm", "0.4.1")


if __name__ == "__main__":
    generate_boolean_graphs()
    generate_quantum_graphs()
    generate_historical_compute_fixtures()
