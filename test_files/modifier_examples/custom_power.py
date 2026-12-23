# /// script
# requires-python = ">=3.13"
# dependencies = [
#    "guppylang @ git+https://github.com/Quantinuum/guppylang.git@dad6710cfb63c867c1bcfa2bbbfad6db02c7a4c9#subdirectory=guppylang",
#    "guppylang-internals @ git+https://github.com/Quantinuum/guppylang.git@dad6710cfb63c867c1bcfa2bbbfad6db02c7a4c9#subdirectory=guppylang-internals",
# ]
# ///
"""Exercise custom power dispatch, forwarding, and loop fallback."""

from pathlib import Path
from sys import argv

from guppylang import enable_experimental_features, guppy
from guppylang.std.angles import pi
from guppylang.std.builtins import array, control, dagger, power
from guppylang.std.debug import state_result
from guppylang.std.num import nat
from guppylang.std.quantum import discard, h, qubit, rz, s, z

enable_experimental_features()


@guppy.unitary
class quarter_turn:
    @guppy(daggerable=True)
    def __call__(q: qubit) -> None:
        rz(q, pi / 2)

    @guppy
    def daggered(q: qubit) -> None:
        rz(q, -pi / 2)

    @guppy
    def controlled[n: nat](q: qubit, controls: array[qubit, n]) -> None:
        with control(controls):
            rz(q, pi / 2)

    @guppy
    def ctrl_daggered[n: nat](q: qubit, controls: array[qubit, n]) -> None:
        with control(controls):
            rz(q, -pi / 2)

    @guppy
    def powered(q: qubit, exponent: nat) -> None:
        rz(q, (pi / 2) * float(exponent))

    @guppy
    def power_daggered(q: qubit, exponent: nat) -> None:
        rz(q, (-pi / 2) * float(exponent))

    @guppy
    def ctrl_powered[n: nat](
        q: qubit, controls: array[qubit, n], exponent: nat
    ) -> None:
        with control(controls):
            rz(q, (pi / 2) * float(exponent))

    @guppy
    def ctrl_power_daggered[n: nat](
        q: qubit, controls: array[qubit, n], exponent: nat
    ) -> None:
        with control(controls):
            rz(q, (-pi / 2) * float(exponent))


@guppy(unitary=True)
def phase(q: qubit) -> None:
    s(q)


@guppy
def main() -> None:
    c0, c1, q = qubit(), qubit(), qubit()
    h(c0)
    h(c1)
    h(q)

    with power(2), power(3):
        quarter_turn(q)
    with power(3), dagger:
        quarter_turn(q)
    with control(c0), power(2):
        quarter_turn(q)
    # Keep separate blocks to forward power through control and dagger.
    with power(2):  # noqa: SIM117
        with control(c0), dagger:
            with control(c1), power(3):
                quarter_turn(q)

    # A lone gate, a multi-call block, and a call without a custom power each use a loop.
    with power(3):
        z(q)
    with power(3):
        quarter_turn(q)
        z(q)
    with power(2):
        phase(q)

    # Unconditional phases cancel up to global phase. Control branches 10 and
    # 11 apply Rz(pi) and Rz(-2*pi) respectively to the |+> target.
    state_result("r", c0, c1, q)
    discard(c0)
    discard(c1)
    discard(q)


program = main.with_minimal_opt().compile_function()
Path(argv[0]).with_suffix(".hugr").write_bytes(program.to_bytes())
