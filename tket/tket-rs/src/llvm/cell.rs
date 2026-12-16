//! Lower shared cell operations with a complete storage and ownership backend.
//!
//! Register [`CellCodegenExtension`] with a [`CellCodegen`] implementation that owns
//! creation, duplication, final extraction and storage reclamation. The backend
//! may emit reference-count arithmetic or delegate ownership to a runtime.
//! [`DefaultCellCodegen`] uses configurable array heap operations, an LLVM-managed count
//! and checked, non-atomic lock state. Concurrent targets must choose a backend
//! that supplies synchronization.
//!
//! `Read`, `Write`, `Swap` and `Map` lock the handle, project only the stored value,
//! then unlock it after accesses end. `Map` holds the lock throughout its callback.
//! Reentrant access through another handle panics in the default backend. Custom
//! backends must also reject reentrant access rather than expose the linear value
//! already owned by the callback.
//! A callback that does not return normally does not unlock the cell.
//!
//! `New`, `Dup` and `Free` delegate their complete ownership transitions to the
//! backend, including any synchronization. After `Free` consumes a handle, the
//! lowering never projects, accesses or unlocks it. `Eq` directly compares opaque
//! handles without invoking any hooks. Threaded handles order operations; separate
//! handles have unspecified relative order unless another dependency orders them.

use crate::extension::cell::{self, CellOp, CellOpDef};
use anyhow::{Result, anyhow, bail};
use hugr::llvm::inkwell::{
    self, IntPredicate,
    context::Context,
    types::{BasicTypeEnum, StructType},
    values::{BasicValueEnum, IntValue, PointerValue},
};
use hugr_core::{
    HugrView, Node,
    extension::prelude::ConstError,
    extension::{prelude::option_type, simple_op::MakeExtensionOp},
    ops::Value,
    types::Signature,
};

use hugr::llvm::{
    CodegenExtension, CodegenExtsBuilder,
    emit::{EmitFuncContext, RowPromise, deaggregate_call_result, emit_value},
    extension::{PreludeCodegen, collections::array::ArrayCodegen},
};

/// A complete backend for cell storage, ownership and synchronization.
///
/// Implement every method together. The backend owns its count and storage layout;
/// the operation lowering assumes only a typed stored value. Handles to the same
/// live cell have the same address, and distinct live cells have distinct addresses.
/// Every successful creation or duplication supplies one linear owner.
///
/// Lifecycle hooks own their synchronization. A Map callback can retain and
/// release other owners while it holds the payload lock. Access hooks provide mutual exclusion
/// and acquire/release synchronization for concurrent accesses. Hooks must leave
/// the builder at the end of an unterminated basic block. Runtime failure must
/// terminate execution rather than return a consumed or invalid handle.
///
/// Use [`DefaultCellCodegen`] for the concrete counted-storage backend.
pub trait CellCodegen: Clone {
    /// Create one owner and transfer `value` into live, correctly aligned storage.
    /// Initialize any ownership metadata and synchronization before returning.
    /// The backend determines its allocation layout and handles allocation failure.
    fn emit_new<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        value: BasicValueEnum<'c>,
    ) -> Result<PointerValue<'c>>;

    /// Retain one additional owner of `ptr`, including from inside a Map callback.
    /// `value_ty` is the LLVM type of that value, not the backend's storage layout.
    /// Both output handles have the same identity as `ptr`.
    fn emit_dup<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        value_ty: BasicTypeEnum<'c>,
    ) -> Result<()>;

    /// Consume one owner and return an `i1` indicating whether it was the last.
    ///
    /// On the last owner, move the stored value to `destination` before reclaiming
    /// storage and any synchronization resources. Otherwise leave the destination
    /// untouched. A Map callback may release an alias while Map owns its handle.
    /// The destination is disjoint, writable storage aligned for `value_ty`, including
    /// a non-null buffer for zero-sized values. No payload destructor is requested.
    ///
    /// The caller consumes this owner. Complete any locking, extraction and
    /// teardown inside this hook.
    /// The caller loads the destination only on the true branch.
    fn emit_free<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        value_ty: BasicTypeEnum<'c>,
        destination: PointerValue<'c>,
    ) -> Result<IntValue<'c>>;

    /// Project live, aligned storage for only the value of type `value_ty`.
    /// Called with the payload lock held. The pointer is used only before unlock;
    /// no reference-count field or backend metadata layout is assumed.
    fn emit_get_ptr<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        value_ty: BasicTypeEnum<'c>,
    ) -> Result<PointerValue<'c>>;

    /// Acquire exclusive access to the stored value through a live owner.
    /// Implementations must panic on reentry through any alias of the same cell.
    fn emit_lock<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
    ) -> Result<()>;

    /// End protected access and publish writes through the still-live owner.
    /// Implementations must panic if the cell is not locked by this execution.
    fn emit_unlock<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
    ) -> Result<()>;
}

/// Counted-storage backend using supplied heap operations and panic lowering.
///
/// Storage holds a count, checked lock state and the value. The supplied array
/// codegen controls allocation/free, and must provide the value's alignment.
/// Allocation failure, count overflow and invalid lock transitions panic through
/// the supplied prelude codegen. Lock state detects reentrant access; it provides
/// no synchronization, so this backend requires sequential execution per cell.
#[derive(Clone, Debug)]
pub struct DefaultCellCodegen<PCG, ACG> {
    prelude: PCG,
    heap: ACG,
}

const CELL_ERROR_SIGNAL: u32 = 2;

impl<PCG: PreludeCodegen, ACG: ArrayCodegen> DefaultCellCodegen<PCG, ACG> {
    /// Use the same heap and panic implementations selected for other extensions.
    pub fn new(prelude: PCG, heap: ACG) -> Self {
        Self { prelude, heap }
    }
}
impl<PCG: PreludeCodegen + Default, ACG: ArrayCodegen + Default> Default
    for DefaultCellCodegen<PCG, ACG>
{
    fn default() -> Self {
        Self::new(PCG::default(), ACG::default())
    }
}
impl<PCG: PreludeCodegen, ACG: ArrayCodegen> CellCodegen for DefaultCellCodegen<PCG, ACG> {
    fn emit_new<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        value: BasicValueEnum<'c>,
    ) -> Result<PointerValue<'c>> {
        let layout = counted_layout(ctx.iw_context(), value.get_type());
        let size = layout
            .size_of()
            .ok_or_else(|| anyhow!("Unsized cell storage"))?;
        let ptr = self.heap.emit_allocate_array(ctx, size)?;
        let failed = ctx.builder().build_is_null(ptr, "cell.alloc.failed")?;
        panic_if(ctx, &self.prelude, failed, "Cell allocation failed")?;
        let (count, value_ptr) = counted_fields(ctx, ptr, value.get_type())?;
        ctx.builder()
            .build_store(count, ctx.iw_context().i64_type().const_int(1, false))?;
        let flag = lock_field(ctx, ptr)?;
        ctx.builder()
            .build_store(flag, ctx.iw_context().bool_type().const_zero())?;
        ctx.builder().build_store(value_ptr, value)?;
        Ok(ptr)
    }

    fn emit_dup<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        value_ty: BasicTypeEnum<'c>,
    ) -> Result<()> {
        let (count_ptr, _) = counted_fields(ctx, ptr, value_ty)?;
        let ty = ctx.iw_context().i64_type();
        let count = ctx
            .builder()
            .build_load(ty, count_ptr, "")?
            .into_int_value();
        let overflow = ctx.builder().build_int_compare(
            IntPredicate::EQ,
            count,
            ty.const_all_ones(),
            "cell.refcount.overflow",
        )?;
        panic_if(
            ctx,
            &self.prelude,
            overflow,
            "Cell reference count overflow",
        )?;
        let count = ctx
            .builder()
            .build_int_add(count, ty.const_int(1, false), "")?;
        ctx.builder().build_store(count_ptr, count)?;
        Ok(())
    }

    fn emit_free<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        value_ty: BasicTypeEnum<'c>,
        destination: PointerValue<'c>,
    ) -> Result<IntValue<'c>> {
        // Map retains an owner throughout its callback, so a release inside
        // that callback cannot take the last-owner branch and touch the payload.
        let (count_ptr, value_ptr) = counted_fields(ctx, ptr, value_ty)?;
        let ty = ctx.iw_context().i64_type();
        let count = ctx
            .builder()
            .build_load(ty, count_ptr, "")?
            .into_int_value();
        let count = ctx
            .builder()
            .build_int_sub(count, ty.const_int(1, false), "")?;
        ctx.builder().build_store(count_ptr, count)?;
        let last = ctx.builder().build_int_compare(
            IntPredicate::EQ,
            count,
            ty.const_zero(),
            "cell.last",
        )?;
        let take = ctx.iw_context().append_basic_block(ctx.func(), "cell.take");
        let exit = ctx
            .iw_context()
            .append_basic_block(ctx.func(), "cell.taken");
        ctx.builder().build_conditional_branch(last, take, exit)?;
        ctx.builder().position_at_end(take);
        let value = ctx
            .builder()
            .build_load(value_ty, value_ptr, "cell.take.value")?;
        ctx.builder().build_store(destination, value)?;
        self.heap.emit_free_array(ctx, ptr)?;
        ctx.builder().build_unconditional_branch(exit)?;
        ctx.builder().position_at_end(exit);
        Ok(last)
    }

    fn emit_get_ptr<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        value_ty: BasicTypeEnum<'c>,
    ) -> Result<PointerValue<'c>> {
        Ok(counted_fields(ctx, ptr, value_ty)?.1)
    }

    fn emit_lock<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
    ) -> Result<()> {
        let flag = lock_field(ctx, ptr)?;
        let locked = ctx
            .builder()
            .build_load(ctx.iw_context().bool_type(), flag, "cell.locked")?
            .into_int_value();
        panic_if(ctx, &self.prelude, locked, "Cell is already locked")?;
        ctx.builder()
            .build_store(flag, ctx.iw_context().bool_type().const_int(1, false))?;
        Ok(())
    }
    fn emit_unlock<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
    ) -> Result<()> {
        let flag = lock_field(ctx, ptr)?;
        let locked = ctx
            .builder()
            .build_load(ctx.iw_context().bool_type(), flag, "cell.locked")?
            .into_int_value();
        let unlocked = ctx.builder().build_not(locked, "")?;
        panic_if(ctx, &self.prelude, unlocked, "Cell is not locked")?;
        ctx.builder()
            .build_store(flag, ctx.iw_context().bool_type().const_zero())?;
        Ok(())
    }
}

fn lock_field<'c, H: HugrView<Node = Node>>(
    ctx: &EmitFuncContext<'c, '_, H>,
    ptr: PointerValue<'c>,
) -> Result<PointerValue<'c>> {
    // The lock field has a fixed offset independent of the stored value type.
    let header = ctx.iw_context().struct_type(
        &[
            ctx.iw_context().i64_type().into(),
            ctx.iw_context().bool_type().into(),
        ],
        false,
    );
    Ok(ctx
        .builder()
        .build_struct_gep(header, ptr, 1, "cell.lock")?)
}

// Counted-storage helpers belong to the concrete backend, not emit_cell_op.
fn counted_layout<'c>(ctx: &'c Context, value_ty: BasicTypeEnum<'c>) -> StructType<'c> {
    ctx.struct_type(
        &[ctx.i64_type().into(), ctx.bool_type().into(), value_ty],
        false,
    )
}

fn counted_fields<'c, H: HugrView<Node = Node>>(
    ctx: &mut EmitFuncContext<'c, '_, H>,
    payload: PointerValue<'c>,
    value_ty: BasicTypeEnum<'c>,
) -> Result<(PointerValue<'c>, PointerValue<'c>)> {
    let layout = counted_layout(ctx.iw_context(), value_ty);
    Ok((
        ctx.builder()
            .build_struct_gep(layout, payload, 0, "cell.count")?,
        ctx.builder()
            .build_struct_gep(layout, payload, 2, "cell.value")?,
    ))
}

fn value_buffer<'c, H: HugrView<Node = Node>>(
    ctx: &mut EmitFuncContext<'c, '_, H>,
    ty: BasicTypeEnum<'c>,
    name: &str,
) -> Result<PointerValue<'c>> {
    // Allocate once in the function prologue, including when Free is in a loop.
    let entry = ctx
        .builder()
        .get_insert_block()
        .unwrap()
        .get_parent()
        .unwrap()
        .get_first_basic_block()
        .unwrap();
    Ok(ctx.build_positioned(entry, |ctx| ctx.builder().build_alloca(ty, name))?)
}

/// Registers the cell type and all cell operations.
#[derive(Clone, Debug, Default)]
pub struct CellCodegenExtension<CCG>(CCG);
impl<CCG: CellCodegen> CellCodegenExtension<CCG> {
    /// Use the supplied runtime hooks.
    pub fn new(ccg: CCG) -> Self {
        Self(ccg)
    }
}
impl<CCG: CellCodegen> From<CCG> for CellCodegenExtension<CCG> {
    fn from(ccg: CCG) -> Self {
        Self::new(ccg)
    }
}
impl<CCG: CellCodegen> CodegenExtension for CellCodegenExtension<CCG> {
    fn add_extension<'a, H: HugrView<Node = Node> + 'a>(
        self,
        builder: CodegenExtsBuilder<'a, H>,
    ) -> CodegenExtsBuilder<'a, H>
    where
        Self: 'a,
    {
        builder
            .custom_type((cell::EXTENSION_ID, cell::CELL_TYPE_ID), |ts, _| {
                Ok(ts.llvm_ptr_type().into())
            })
            .simple_extension_op::<CellOpDef>(move |ctx, args, _| {
                let op = CellOp::from_extension_op(args.node().as_ref())?;
                emit_cell_op(&self.0, ctx, op, args.inputs, args.outputs)
            })
    }
}

fn panic_if<H: HugrView<Node = Node>>(
    ctx: &mut EmitFuncContext<H>,
    prelude: &impl PreludeCodegen,
    cond: IntValue,
    message: &str,
) -> Result<()> {
    let failed = ctx
        .iw_context()
        .append_basic_block(ctx.func(), "cell.panic");
    let success = ctx
        .iw_context()
        .append_basic_block(ctx.func(), "cell.continue");
    ctx.builder()
        .build_conditional_branch(cond, failed, success)?;
    ctx.builder().position_at_end(failed);
    let err = prelude.emit_const_error(ctx, &ConstError::new(CELL_ERROR_SIGNAL, message))?;
    prelude.emit_panic(ctx, err)?;
    ctx.builder().build_unreachable()?;
    ctx.builder().position_at_end(success);
    Ok(())
}

fn emit_cell_op<'c, H: HugrView<Node = Node>>(
    ccg: &impl CellCodegen,
    ctx: &mut EmitFuncContext<'c, '_, H>,
    op: CellOp,
    inputs: Vec<BasicValueEnum<'c>>,
    outputs: RowPromise<'c>,
) -> Result<()> {
    if op.def == CellOpDef::Eq {
        let equal = ctx.builder().build_int_compare(
            IntPredicate::EQ,
            inputs[0].into_pointer_value(),
            inputs[1].into_pointer_value(),
            "cell.eq",
        )?;
        let true_val = emit_value(ctx, &Value::true_val())?;
        let false_val = emit_value(ctx, &Value::false_val())?;
        let equal = ctx.builder().build_select(equal, true_val, false_val, "")?;
        return outputs.finish(ctx.builder(), [inputs[0], inputs[1], equal]);
    }
    let value_ty = ctx.llvm_type(&op.ty)?;
    if op.def == CellOpDef::New {
        let ptr = ccg.emit_new(ctx, inputs[0])?;
        return outputs.finish(ctx.builder(), [ptr.into()]);
    }
    let cell = inputs[0].into_pointer_value();
    if op.def == CellOpDef::Dup {
        ccg.emit_dup(ctx, cell, value_ty)?;
        return outputs.finish(ctx.builder(), [cell.into(), cell.into()]);
    }
    if op.def == CellOpDef::Free {
        let destination = value_buffer(ctx, value_ty, "cell.free.value")?;
        let last = ccg.emit_free(ctx, cell, value_ty, destination)?;
        let some_bb = ctx
            .iw_context()
            .append_basic_block(ctx.func(), "cell.free.some");
        let none_bb = ctx
            .iw_context()
            .append_basic_block(ctx.func(), "cell.free.none");
        let exit = ctx
            .iw_context()
            .append_basic_block(ctx.func(), "cell.free.exit");
        let option = option_type([op.ty]);
        let sum_ty = ctx.llvm_sum_type(option.clone())?;
        let mailbox = ctx.new_row_mail_box([&option.into()], "cell.free.result")?;
        ctx.builder()
            .build_conditional_branch(last, some_bb, none_bb)?;
        ctx.builder().position_at_end(some_bb);
        let value = ctx
            .builder()
            .build_load(value_ty, destination, "cell.free.extracted")?;
        let some = sum_ty.build_tag(ctx.builder(), 1, vec![value])?;
        mailbox.promise().finish(ctx.builder(), [some.into()])?;
        ctx.builder().build_unconditional_branch(exit)?;
        ctx.builder().position_at_end(none_bb);
        let none = sum_ty.build_tag(ctx.builder(), 0, vec![])?;
        mailbox.promise().finish(ctx.builder(), [none.into()])?;
        ctx.builder().build_unconditional_branch(exit)?;
        ctx.builder().position_at_end(exit);
        return outputs.finish(ctx.builder(), mailbox.read_vec(ctx.builder(), [])?);
    }
    ccg.emit_lock(ctx, cell)?;
    let value_ptr = ccg.emit_get_ptr(ctx, cell, value_ty)?;
    let results = match op.def {
        CellOpDef::Read => vec![
            cell.into(),
            ctx.builder().build_load(value_ty, value_ptr, "cell.read")?,
        ],
        CellOpDef::Write => {
            ctx.builder().build_store(value_ptr, inputs[1])?;
            vec![cell.into()]
        }
        CellOpDef::Swap => {
            let old = ctx.builder().build_load(value_ty, value_ptr, "cell.old")?;
            ctx.builder().build_store(value_ptr, inputs[1])?;
            vec![cell.into(), old]
        }
        CellOpDef::Map => {
            let mut in_row = vec![op.ty.clone()];
            in_row.extend(op.map_signature.input().iter().cloned());
            let mut out_row = vec![op.ty];
            out_row.extend(op.map_signature.output().iter().cloned());
            let callback_ty = ctx.llvm_func_type(&Signature::new(in_row, out_row))?;
            let value = ctx
                .builder()
                .build_load(value_ty, value_ptr, "cell.map.input")?;
            let mut args = vec![value.into()];
            args.extend(
                inputs[2..]
                    .iter()
                    .copied()
                    .map(inkwell::values::BasicMetadataValueEnum::from),
            );
            let call = ctx.builder().build_indirect_call(
                callback_ty,
                inputs[1].into_pointer_value(),
                &args,
                "cell.map",
            )?;
            let mut values =
                deaggregate_call_result(ctx.builder(), call, 1 + op.map_signature.output().len())?;
            ctx.builder().build_store(value_ptr, values[0])?;
            values[0] = cell.into();
            values
        }
        _ => bail!("Unsupported cell operation: {:?}", op.def),
    };
    ccg.emit_unlock(ctx, cell)?;
    outputs.finish(ctx.builder(), results)
}

#[cfg(test)]
mod test;
