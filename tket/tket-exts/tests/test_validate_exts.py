import warnings
from collections.abc import Callable

import pytest
import tket_exts
from hugr.build import Dfg
from hugr.cli import validate
from hugr.ops import ExtOp
from hugr.std.float import FLOAT_T
from hugr.std.int import int_t
from hugr.tys import Bool, ExtType, FunctionType, Qubit, Type
from tket_exts.tket._util import TketExtension


def ext_cell() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.cell
    return (
        ext,
        [ext.cell_t(Qubit)],
        [
            ext.new(Qubit),
            ext.read(Bool),
            ext.write(Bool),
            ext.swap(Qubit),
            ext.dup(Qubit),
            ext.eq(Qubit),
            ext.free(Qubit),
            ext.map(Qubit, extra_inputs=[Bool], extra_outputs=[Bool, Qubit]),
        ],
    )


@pytest.mark.parametrize("op", ext_cell()[2], ids=lambda op: op.op_def().name)
def test_cell_signature(op: ExtOp) -> None:
    graph = Dfg(*op.outer_signature().input)
    graph.set_outputs(*graph.add_op(op, *graph.inputs()))
    validate(graph.hugr.to_package().to_bytes())


def ext_debug() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.debug
    return (
        ext,
        [],
        [ext.state_result("test", 2)],
    )


def ext_gpu() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.gpu
    inputs: list[Type] = [int_t(5)]
    outputs: list[Type] = [FLOAT_T, int_t(6)]
    return (
        ext,
        [ext.context, ext.func([], []), ext.module, ext.result([])],
        [
            ext.call(inputs, outputs),
            ext.dispose_context,
            ext.get_context,
            ext.lookup_by_id(42, inputs, outputs),
            ext.lookup_by_name("test", inputs, outputs),
            ext.read_result(outputs),
        ],
    )


def ext_guppy() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.guppy
    rot_t = tket_exts.rotation.rotation  # Arbitrary non-linear type for testing.
    return (
        ext,
        [],
        [ext.drop(rot_t)],
    )


def ext_futures() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.futures
    rot_t = tket_exts.rotation.rotation  # Arbitrary non-linear type for testing.
    return (
        ext,
        [ext.future_t(rot_t)],
        [ext.dup(rot_t), ext.free(rot_t), ext.read(rot_t)],
    )


def ext_measurement() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.measurement
    return (
        ext,
        [ext.measurement_t],
        [ext.read],
    )


def ext_globals() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.globals
    return (
        ext,
        [],
        [
            ext.with_op("test-name", Bool.type_arg(), [Qubit], [Qubit, FLOAT_T]),
            ext.map("test-name", Bool.type_arg(), [Qubit], [Qubit, FLOAT_T]),
        ],
    )


def ext_qsystem_helios() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.qsystem_helios
    return (
        ext,
        [],
        [
            ext.lazy_measure,
            ext.lazy_measure_leaked,
            ext.lazy_measure_reset,
            ext.phasedX,
            ext.qFree,
            ext.reset,
            ext.runtime_barrier(2),
            ext.Rz,
            ext.try_QAlloc,
            ext.ZZPhase,
            ext.future_to_measurement,
        ],
    )


def ext_qsystem_sol() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.qsystem_sol
    return (
        ext,
        [],
        [
            ext.lazy_measure,
            ext.lazy_measure_leaked,
            ext.lazy_measure_reset,
            ext.phasedX,
            ext.phasedXX,
            ext.qFree,
            ext.reset,
            ext.runtime_barrier(2),
            ext.Rz,
            ext.try_QAlloc,
            ext.future_to_measurement,
        ],
    )


def ext_qsystem_random() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.qsystem_random
    return (
        ext,
        [ext.context],
        [
            ext.delete_RNGContext,
            ext.new_RNGContext,
            ext.random_float,
            ext.random_int,
            ext.random_int_bounded,
            ext.random_advance,
        ],
    )


def ext_qsystem_utils() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.qsystem_utils
    return (
        ext,
        [],
        [ext.get_current_shot],
    )


def ext_quantum() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.quantum
    return (
        ext,
        [],
        [
            ext.CRz,
            ext.CX,
            ext.CY,
            ext.CZ,
            ext.H,
            ext.measure,
            ext.measure_free,
            ext.qAlloc,
            ext.qFree,
            ext.reset,
            ext.Rx,
            ext.Ry,
            ext.Rz,
            ext.S,
            ext.Sdg,
            ext.T,
            ext.Tdg,
            ext.toffoli,
            ext.try_QAlloc,
            ext.V,
            ext.Vdg,
            ext.X,
            ext.Y,
            ext.Z,
            ext.symbolic_angle("test"),
        ],
    )


def ext_pauli_exp() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.pauli_exp
    return ext, [], [ext.pauli_exp(4, [0, 1, 2, 3])]


def ext_result() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.result
    return (
        ext,
        [],
        [
            ext.result_array_bool("test", 2),
            ext.result_array_f64("test", 2),
            ext.result_array_int("test", 2, 5),
            ext.result_array_uint("test", 2, 6),
            ext.result_bool("test"),
            ext.result_f64("test"),
            ext.result_int("test", 5),
            ext.result_uint("test", 6),
        ],
    )


def ext_rotation() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.rotation
    return (
        ext,
        [ext.rotation],
        [ext.from_halfturns, ext.from_halfturns_unchecked, ext.radd, ext.to_halfturns],
    )


def ext_tket1() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.tket1
    return (
        ext,
        [],
        [ext.tk1op("{}", FunctionType([Qubit], [Qubit]))],
    )


def ext_wasm() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.wasm
    inputs: list[Type] = [int_t(5)]
    outputs: list[Type] = [FLOAT_T, int_t(6)]
    return (
        ext,
        [ext.context, ext.func([], []), ext.module, ext.result([])],
        [
            ext.call(inputs, outputs),
            ext.dispose_context,
            ext.get_context,
            ext.lookup_by_id(42, inputs, outputs),
            ext.lookup_by_name("test", inputs, outputs),
            ext.read_result(outputs),
        ],
    )


def ext_argument() -> tuple[TketExtension, list[ExtType], list[ExtOp]]:
    ext = tket_exts.argument
    return (
        ext,
        [],
        [ext.read_arg("test", Bool)],
    )


@pytest.mark.parametrize(
    "ext_vals",
    [
        ext_cell,
        ext_debug,
        ext_gpu,
        ext_guppy,
        ext_futures,
        ext_globals,
        ext_measurement,
        ext_qsystem_helios,
        ext_qsystem_sol,
        ext_qsystem_random,
        ext_qsystem_utils,
        ext_quantum,
        ext_pauli_exp,
        ext_result,
        ext_rotation,
        ext_tket1,
        ext_wasm,
        ext_argument,
    ],
)
def test_exported_extension(
    ext_vals: Callable[[], tuple[TketExtension, list[ExtType], list[ExtOp]]],
):
    (ext, instantiated_types, instantiated_ops) = ext_vals()

    e = ext()
    assert e.version == ext.version

    types = ext.TYPES()
    assert len(types) == len(e.types)
    assert len(instantiated_types) == len(types), (
        "Please add missing type tests for " + e.name
    )
    for ty in instantiated_types:
        assert ty.type_def.name in e.types
        assert len(ty.type_def.params) == len(ty.args)

    ops = ext.OPS()
    assert len(ops) == len(e.operations)
    assert len(instantiated_ops) == len(ops), (
        "Please add missing op tests for " + e.name
    )
    registry = tket_exts.tket_registry()
    for op in instantiated_ops:
        assert op.op_def().name in e.operations
        if op.args:
            graph = Dfg(*op.outer_signature().input)
            graph.set_outputs(*graph.add_op(op, *graph.inputs()))
            # Rejects conflicting concrete and computed signatures
            validate(graph.hugr.to_package(registry).to_bytes())


def check_warnings() -> None:
    # QSystemExtension is deprecated, so we expect a warning when calling it.
    with pytest.warns(DeprecationWarning, match="QSystemExtension"):
        tket_exts.qsystem()

    # Loading the full extension registry should not emit any warnings,
    # even though it includes the deprecated QSystemExtension.
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        tket_exts.tket_registry()
