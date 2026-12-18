"""Shared mutable cells with explicitly managed handles."""

import functools
from collections.abc import Sequence

from hugr.ext import Extension, OpDef, TypeDef
from hugr.ops import ExtOp
from hugr.tys import Bool, ExtType, FunctionType, ListArg, Option, Type, TypeTypeArg

from ._util import TketExtension, load_extension


class CellExtension(TketExtension):
    """Operations on linear handles to shared mutable storage."""

    @functools.cache
    def __call__(self) -> Extension:
        """Return the Cell extension."""
        return load_extension("tket.cell")

    def TYPES(self) -> list[TypeDef]:
        return [self.cell_t_def]

    def OPS(self) -> list[OpDef]:
        return list(self().operations.values())

    @functools.cached_property
    def cell_t_def(self) -> TypeDef:
        """Return the generic cell handle type definition."""
        return self().get_type("cell")

    def cell_t(self, payload: Type) -> ExtType:
        """Return the handle type for a cell storing the given payload."""
        return self.cell_t_def.instantiate([TypeTypeArg(payload)])

    def new(self, payload: Type) -> ExtOp:
        """Create a cell containing the input value."""
        return self._instantiate("New", payload, [payload], [self.cell_t(payload)])

    def read(self, payload: Type) -> ExtOp:
        """Return the handle and a copy of its copyable payload."""
        handle = self.cell_t(payload)
        return self._instantiate("Read", payload, [handle], [handle, payload])

    def write(self, payload: Type) -> ExtOp:
        """Replace a copyable payload and return the handle."""
        handle = self.cell_t(payload)
        return self._instantiate("Write", payload, [handle, payload], [handle])

    def swap(self, payload: Type) -> ExtOp:
        """Replace the payload and return the handle and the old value."""
        handle = self.cell_t(payload)
        return self._instantiate("Swap", payload, [handle, payload], [handle, payload])

    def dup(self, payload: Type) -> ExtOp:
        """Return two handles to the same cell."""
        handle = self.cell_t(payload)
        return self._instantiate("Dup", payload, [handle], [handle, handle])

    def eq(self, payload: Type) -> ExtOp:
        """Return both handles in input order, followed by their identity comparison."""
        handle = self.cell_t(payload)
        return self._instantiate(
            "Eq", payload, [handle, handle], [handle, handle, Bool]
        )

    def free(self, payload: Type) -> ExtOp:
        """Release a handle, returning the payload only for the last handle."""
        return self._instantiate(
            "Free", payload, [self.cell_t(payload)], [Option(payload)]
        )

    def map(
        self,
        payload: Type,
        extra_inputs: Sequence[Type] = (),
        extra_outputs: Sequence[Type] = (),
    ) -> ExtOp:
        """Replace the payload via a callback and return the handle and extra outputs.

        The payload is the callback's first input and its replacement is the
        callback's first output.
        """
        handle = self.cell_t(payload)
        callback = FunctionType([payload, *extra_inputs], [payload, *extra_outputs])
        args = [
            TypeTypeArg(payload),
            ListArg([TypeTypeArg(ty) for ty in extra_inputs]),
            ListArg([TypeTypeArg(ty) for ty in extra_outputs]),
        ]
        signature = FunctionType(
            [handle, callback, *extra_inputs], [handle, *extra_outputs]
        )
        return self().get_op("Map").instantiate(args, signature)

    def _instantiate(
        self, name: str, payload: Type, inputs: list[Type], outputs: list[Type]
    ) -> ExtOp:
        signature = FunctionType(inputs, outputs)
        return self().get_op(name).instantiate([TypeTypeArg(payload)], signature)
