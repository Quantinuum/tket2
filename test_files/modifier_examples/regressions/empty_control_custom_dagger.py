# /// script
# requires-python = ">=3.13"
# dependencies = [
#    "guppylang==1.2.1",
# ]
# ///
"""Exercise a custom dagger implementation with a zero-length control array."""

from pathlib import Path

from guppylang import guppy
from guppylang.std.builtins import array, control, dagger
from guppylang.std.quantum import qubit, s, sdg


@guppy.unitary
class phase:
    @guppy(unitary=True)
    def __call__(q: qubit) -> None:
        s(q)

    @guppy
    def daggered(q: qubit) -> None:
        sdg(q)


@guppy
def main(q: qubit, controls: array[qubit, 0]) -> None:
    # This call makes Guppy register the custom dagger implementation.
    with dagger:
        phase(q)
    with control(controls), dagger:
        phase(q)


program = main.with_minimal_opt().compile_function()
Path(__file__).with_suffix(".hugr").write_bytes(program.to_bytes())
