use super::*;
use crate::extension::{REGISTRY, cell::CellOpBuilder};
use hugr::llvm::inkwell::{self, types::BasicType};
use hugr::llvm::{
    emit::{
        EmitDebugInfo,
        test::{Emission, SimpleHugrConfig},
    },
    extension::{DefaultPreludeCodegen, collections::array::DefaultArrayCodegen},
    test::{TestContext, exec_ctx},
    utils::{IntOpBuilder, LogicOpBuilder, fat::FatExt},
};
use hugr_core::{
    Hugr,
    builder::{Dataflow, DataflowHugr, DataflowSubContainer, HugrBuilder},
    extension::prelude::{UnwrapBuilder, bool_t},
    std_extensions::arithmetic::int_types::{ConstInt, int_type},
    types::Type,
};
use rstest::rstest;

fn configure(ctx: &mut TestContext) {
    ctx.add_extensions(|b| {
        b.add_default_prelude_extensions()
            .add_default_int_extensions()
            .add_logic_extensions()
            .add_extension(CellCodegenExtension::new(DefaultCellCodegen::new(
                DefaultPreludeCodegen,
                DefaultArrayCodegen,
            )))
    });
}

fn lifecycle() -> Hugr {
    let ty = int_type(6);
    SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_outs([bool_t()])
        .finish(|mut b| {
            let one = b.add_load_value(ConstInt::new_u(6, 1).unwrap());
            let two = b.add_load_value(ConstInt::new_u(6, 2).unwrap());
            let three = b.add_load_value(ConstInt::new_u(6, 3).unwrap());
            let cell = b.add_new_cell(one).unwrap();
            let (a, other) = b.add_dup_cell(cell, ty.clone()).unwrap();
            let a = b.add_write_cell(a, two).unwrap();
            let (a, read) = b.add_read_cell(a, ty.clone()).unwrap();
            let (a, old) = b.add_swap_cell(a, three).unwrap();
            let none = b.add_free_cell(a, ty.clone()).unwrap();
            b.build_unwrap_sum::<0>(0, option_type([ty.clone()]), none)
                .unwrap();
            let some = b.add_free_cell(other, ty.clone()).unwrap();
            // The two handles alone do not order their Free operations.
            b.set_order(&none.node(), &some.node());
            let [last] = b.build_unwrap_sum(1, option_type([ty]), some).unwrap();
            let read_ok = b.add_ieq(6, read, two).unwrap();
            let old_ok = b.add_ieq(6, old, two).unwrap();
            let last_ok = b.add_ieq(6, last, three).unwrap();
            let ok = b.add_and(read_ok, old_ok).unwrap();
            let ok = b.add_and(ok, last_ok).unwrap();
            b.finish_hugr_with_outputs([ok]).unwrap()
        })
}

#[rstest]
fn exec_lifecycle(mut exec_ctx: TestContext) {
    configure(&mut exec_ctx);
    assert!(exec_ctx.exec_hugr::<bool>(lifecycle(), "main"));
}

#[rstest]
#[case(false)]
#[case(true)]
fn exec_map(mut exec_ctx: TestContext, #[case] extra: bool) {
    configure(&mut exec_ctx);
    let ty = int_type(6);
    let hugr = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_outs([ty.clone()])
        .finish(|mut b| {
            let mut row = vec![ty.clone()];
            if extra {
                row.push(ty.clone());
            }
            let mut mb = b.module_root_builder();
            let mut callback = mb
                .define_function("update", Signature::new_endo(row))
                .unwrap();
            let ins = callback.input_wires().collect::<Vec<_>>();
            let delta = if extra {
                ins[1]
            } else {
                callback.add_load_value(ConstInt::new_u(6, 4).unwrap())
            };
            let next = callback.add_iadd(6, ins[0], delta).unwrap();
            let out = if extra {
                vec![next, ins[0]]
            } else {
                vec![next]
            };
            let callback = callback.finish_with_outputs(out).unwrap();
            let function = b.load_func(callback.handle(), &[]).unwrap();
            let value = b.add_load_value(ConstInt::new_u(6, 10).unwrap());
            let cell = b.add_new_cell(value).unwrap();
            let inputs = if extra {
                vec![b.add_load_value(ConstInt::new_u(6, 4).unwrap())]
            } else {
                vec![]
            };
            let outputs = if extra { vec![ty.clone()] } else { vec![] };
            let (cell, extras) = b
                .add_map_cell(cell, function, ty.clone(), inputs, outputs)
                .unwrap();
            let freed = b.add_free_cell(cell, ty.clone()).unwrap();
            let [value] = b.build_unwrap_sum(1, option_type([ty]), freed).unwrap();
            let value = if extra {
                b.add_iadd(6, value, extras[0]).unwrap()
            } else {
                value
            };
            b.finish_hugr_with_outputs([value]).unwrap()
        });
    assert_eq!(
        exec_ctx.exec_hugr_u64(hugr, "main"),
        if extra { 24 } else { 14 }
    );
}

#[rstest]
#[case(false)]
#[case(true)]
fn exec_linear_nested_cell(mut exec_ctx: TestContext, #[case] runtime: bool) {
    configure(&mut exec_ctx);
    if runtime {
        exec_ctx.add_extensions(|b| b.add_extension(CellCodegenExtension::new(HookCodegen)));
    }
    let ty = int_type(6);
    let hugr = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_outs([ty.clone()])
        .finish(|mut b| {
            let value = b.add_load_value(ConstInt::new_u(6, 42).unwrap());
            let inner = b.add_new_cell(value).unwrap();
            let outer = b.add_new_cell(inner).unwrap();
            let inner_ty = cell::cell_type(ty.clone());
            let (lhs, rhs) = b.add_dup_cell(outer, inner_ty.clone()).unwrap();
            let (lhs, rhs, equal) = b.add_eq_cell(lhs, rhs, inner_ty.clone()).unwrap();
            b.build_unwrap_sum::<0>(1, hugr_core::types::SumType::new_unary(2), equal)
                .unwrap();
            let first = b.add_free_cell(lhs, inner_ty.clone()).unwrap();
            b.build_unwrap_sum::<0>(0, option_type([inner_ty.clone()]), first)
                .unwrap();
            let outer = b.add_free_cell(rhs, inner_ty.clone()).unwrap();
            b.set_order(&first.node(), &outer.node());
            let [inner] = b
                .build_unwrap_sum(1, option_type([inner_ty]), outer)
                .unwrap();
            let inner = b.add_free_cell(inner, ty.clone()).unwrap();
            let [value] = b.build_unwrap_sum(1, option_type([ty]), inner).unwrap();
            b.finish_hugr_with_outputs([value]).unwrap()
        });
    assert_eq!(
        if runtime {
            exec_runtime_u64(&exec_ctx, &hugr)
        } else {
            exec_ctx.exec_hugr_u64(hugr, "main")
        },
        42
    );
}

#[rstest]
#[case(false)]
#[case(true)]
fn exec_zero_sized_value(mut exec_ctx: TestContext, #[case] runtime: bool) {
    configure(&mut exec_ctx);
    if runtime {
        exec_ctx.add_extensions(|b| b.add_extension(CellCodegenExtension::new(HookCodegen)));
    }
    let hugr = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .finish(|mut b| {
            let unit = b.make_tuple([]).unwrap();
            let cell = b.add_new_cell(unit).unwrap();
            let freed = b.add_free_cell(cell, Type::UNIT).unwrap();
            b.build_unwrap_sum::<1>(1, option_type([Type::UNIT]), freed)
                .unwrap();
            b.finish_hugr_with_outputs([]).unwrap()
        });
    if runtime {
        with_runtime_engine(&exec_ctx, &hugr, |engine| {
            // This entry has no arguments or results.
            unsafe {
                engine
                    .get_function::<unsafe extern "C" fn()>("main")
                    .unwrap()
                    .call()
            }
        });
    } else {
        exec_ctx.exec_hugr::<()>(hugr, "main");
    }
}

fn emit<'c>(ctx: &'c TestContext, hugr: &'c Hugr) -> Emission<'c> {
    let emission = Emission::emit_hugr(
        hugr.fat_root().unwrap(),
        ctx.get_emit_hugr(),
        EmitDebugInfo::Exclude,
    )
    .unwrap();
    emission.verify().unwrap();
    emission
}

#[rstest]
#[case(false)]
#[case(true)]
fn exec_map_linear_payload_and_extra(mut exec_ctx: TestContext, #[case] runtime: bool) {
    configure(&mut exec_ctx);
    if runtime {
        exec_ctx.add_extensions(|b| b.add_extension(CellCodegenExtension::new(HookCodegen)));
    }
    let int = int_type(6);
    let inner = cell::cell_type(int.clone());
    let hugr = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_outs([bool_t()])
        .finish(|mut b| {
            let mut mb = b.module_root_builder();
            let callback = mb
                .define_function(
                    "exchange",
                    Signature::new_endo([inner.clone(), inner.clone()]),
                )
                .unwrap();
            let [old, new] = callback.input_wires_arr();
            let callback = callback.finish_with_outputs([new, old]).unwrap();
            let function = b.load_func(callback.handle(), &[]).unwrap();
            let ten = b.add_load_value(ConstInt::new_u(6, 10).unwrap());
            let twenty = b.add_load_value(ConstInt::new_u(6, 20).unwrap());
            let initial = b.add_new_cell(ten).unwrap();
            let replacement = b.add_new_cell(twenty).unwrap();
            let outer = b.add_new_cell(initial).unwrap();
            let (outer, extra) = b
                .add_map_cell(
                    outer,
                    function,
                    inner.clone(),
                    [replacement],
                    [inner.clone()],
                )
                .unwrap();
            let old = b.add_free_cell(extra[0], int.clone()).unwrap();
            let [old] = b
                .build_unwrap_sum(1, option_type([int.clone()]), old)
                .unwrap();
            let outer = b.add_free_cell(outer, inner.clone()).unwrap();
            let [current] = b.build_unwrap_sum(1, option_type([inner]), outer).unwrap();
            let current = b.add_free_cell(current, int.clone()).unwrap();
            let [current] = b.build_unwrap_sum(1, option_type([int]), current).unwrap();
            let returned_old = b.add_ieq(6, old, ten).unwrap();
            let stored_new = b.add_ieq(6, current, twenty).unwrap();
            let ok = b.add_and(returned_old, stored_new).unwrap();
            b.finish_hugr_with_outputs([ok]).unwrap()
        });
    assert!(if runtime {
        exec_runtime_bool(&exec_ctx, &hugr)
    } else {
        exec_ctx.exec_hugr::<bool>(hugr, "main")
    });
}

#[rstest]
fn custom_mutex_makes_concurrent_map_exclusive(mut exec_ctx: TestContext) {
    use std::{
        cell::UnsafeCell,
        sync::atomic::{AtomicBool, Ordering},
    };

    // The host owns this cell. The JIT only needs the three payload-access hooks.
    struct MapCell {
        locked: AtomicBool,
        value: UnsafeCell<u64>,
    }
    // Each JIT access to value is guarded by the acquire/release hooks below.
    unsafe impl Sync for MapCell {}
    extern "C" fn lock(cell: &MapCell) {
        while cell.locked.swap(true, Ordering::Acquire) {
            std::hint::spin_loop();
        }
    }
    extern "C" fn get_ptr(cell: &MapCell) -> *mut u64 {
        cell.value.get()
    }
    extern "C" fn unlock(cell: &MapCell) {
        cell.locked.store(false, Ordering::Release);
    }

    configure(&mut exec_ctx);
    exec_ctx.add_extensions(|b| b.add_extension(CellCodegenExtension::new(HookCodegen)));
    let ty = int_type(6);
    let cell_ty = cell::cell_type(ty.clone());
    let hugr = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_ins([cell_ty.clone()])
        .with_outs([cell_ty])
        .finish(|mut b| {
            let mut mb = b.module_root_builder();
            let mut callback = mb
                .define_function("increment", Signature::new_endo([ty.clone()]))
                .unwrap();
            let [value] = callback.input_wires_arr();
            let one = callback.add_load_value(ConstInt::new_u(6, 1).unwrap());
            let value = callback.add_iadd(6, value, one).unwrap();
            let callback = callback.finish_with_outputs([value]).unwrap();
            let function = b.load_func(callback.handle(), &[]).unwrap();
            let [cell] = b.input_wires_arr();
            let (cell, _) = b.add_map_cell(cell, function, ty, [], []).unwrap();
            b.finish_hugr_with_outputs([cell]).unwrap()
        });
    let emission = emit(&exec_ctx, &hugr);
    let function = emission.module().get_function("main").unwrap();
    function.set_linkage(inkwell::module::Linkage::External);
    let engine = emission
        .module()
        .create_jit_execution_engine(inkwell::OptimizationLevel::Aggressive)
        .unwrap();
    for (name, address) in [
        ("test_cell_lock", lock as *const () as usize),
        ("test_cell_get_ptr", get_ptr as *const () as usize),
        ("test_cell_unlock", unlock as *const () as usize),
    ] {
        engine.add_global_mapping(&emission.module().get_function(name).unwrap(), address);
    }
    // The graph takes and returns one opaque handle. The engine outlives the workers.
    let map = unsafe {
        engine
            .get_function::<unsafe extern "C" fn(*const MapCell) -> *const MapCell>("main")
            .unwrap()
            .as_raw()
    };
    let mut cell = MapCell {
        locked: AtomicBool::new(false),
        value: UnsafeCell::new(0),
    };
    std::thread::scope(|scope| {
        let cell = &cell;
        for _ in 0..4 {
            scope.spawn(move || {
                for _ in 0..2000 {
                    assert!(std::ptr::eq(unsafe { map(cell) }, cell));
                }
            });
        }
    });
    // All workers have joined, so no concurrent access to the value remains.
    assert_eq!(*cell.value.get_mut(), 8000);
}

#[derive(Clone)]
struct HookCodegen;

fn hook_void<H: HugrView<Node = Node>>(
    ctx: &mut EmitFuncContext<H>,
    name: &str,
    ptr: PointerValue,
) -> Result<()> {
    let function = ctx.get_extern_func(
        name,
        ctx.iw_context()
            .void_type()
            .fn_type(&[ctx.llvm_ptr_type().into()], false),
    )?;
    ctx.builder().build_call(function, &[ptr.into()], "")?;
    Ok(())
}

impl CellCodegen for HookCodegen {
    fn emit_new<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        value: BasicValueEnum<'c>,
    ) -> Result<PointerValue<'c>> {
        let ty = value.get_type();
        let source = value_buffer(ctx, ty, "test.source")?;
        ctx.builder().build_store(source, value)?;
        let i64_t = ctx.iw_context().i64_type();
        let function = ctx.get_extern_func(
            "test_cell_create",
            ctx.llvm_ptr_type().fn_type(
                &[i64_t.into(), i64_t.into(), ctx.llvm_ptr_type().into()],
                false,
            ),
        )?;
        Ok(ctx
            .builder()
            .build_call(
                function,
                &[
                    ty.size_of().unwrap().into(),
                    ty.get_alignment().into(),
                    source.into(),
                ],
                "",
            )?
            .try_as_basic_value()
            .unwrap_basic()
            .into_pointer_value())
    }

    fn emit_dup<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        _value_ty: BasicTypeEnum<'c>,
    ) -> Result<()> {
        hook_void(ctx, "test_cell_dup", ptr)
    }

    fn emit_free<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        _value_ty: BasicTypeEnum<'c>,
        destination: PointerValue<'c>,
    ) -> Result<IntValue<'c>> {
        let function = ctx.get_extern_func(
            "test_cell_release",
            ctx.iw_context().bool_type().fn_type(
                &[ctx.llvm_ptr_type().into(), ctx.llvm_ptr_type().into()],
                false,
            ),
        )?;
        Ok(ctx
            .builder()
            .build_call(function, &[ptr.into(), destination.into()], "test.final")?
            .try_as_basic_value()
            .unwrap_basic()
            .into_int_value())
    }

    fn emit_get_ptr<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
        _value_ty: BasicTypeEnum<'c>,
    ) -> Result<PointerValue<'c>> {
        let function = ctx.get_extern_func(
            "test_cell_get_ptr",
            ctx.llvm_ptr_type()
                .fn_type(&[ctx.llvm_ptr_type().into()], false),
        )?;
        Ok(ctx
            .builder()
            .build_call(function, &[ptr.into()], "")?
            .try_as_basic_value()
            .unwrap_basic()
            .into_pointer_value())
    }

    fn emit_lock<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
    ) -> Result<()> {
        hook_void(ctx, "test_cell_lock", ptr)
    }

    fn emit_unlock<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
    ) -> Result<()> {
        hook_void(ctx, "test_cell_unlock", ptr)
    }
}

struct RuntimeAllocation {
    layout: std::alloc::Layout,
    offset: usize,
    tail: usize,
    size: usize,
    refs: u64,
    locked: bool,
}
const GUARD: u64 = 0x1234_5678_9abc_def0;
impl RuntimeAllocation {
    fn check_guards(&self, ptr: *mut u8) {
        // These aligned guard words are initialized on allocation and stay live
        // until final release. They surround the value-only payload.
        assert_eq!(unsafe { ptr.cast::<u64>().read() }, GUARD);
        assert_eq!(unsafe { ptr.add(self.tail).cast::<u64>().read() }, GUARD);
    }
}
thread_local! {
    static EVENTS: std::cell::RefCell<Vec<&'static str>> = const { std::cell::RefCell::new(Vec::new()) };
    // The count lives only in Rust metadata, completely outside the LLVM payload.
    static ALLOCATIONS: std::cell::RefCell<std::collections::BTreeMap<usize, RuntimeAllocation>> = const { std::cell::RefCell::new(std::collections::BTreeMap::new()) };
}
fn event(name: &'static str) {
    EVENTS.with_borrow_mut(|events| events.push(name));
}
extern "C" fn hook_create(size: u64, align: u64, source: *const u8) -> *mut u8 {
    let value = std::alloc::Layout::from_size_align(size as usize, align as usize).unwrap();
    let (layout, offset) = std::alloc::Layout::new::<u64>().extend(value).unwrap();
    let (layout, tail) = layout.extend(std::alloc::Layout::new::<u64>()).unwrap();
    // The JIT supplies a typed, aligned source, and creation transfers its value.
    // Raw byte copying preserves any uninitialized padding without inspecting it.
    let ptr = unsafe { std::alloc::alloc(layout) };
    assert!(!ptr.is_null());
    unsafe {
        ptr.cast::<u64>().write(GUARD);
        ptr.add(tail).cast::<u64>().write(GUARD);
        if size != 0 {
            std::ptr::copy_nonoverlapping(source, ptr.add(offset), size as usize);
        }
    }
    let old = ALLOCATIONS.with_borrow_mut(|allocs| {
        allocs.insert(
            ptr as usize,
            RuntimeAllocation {
                layout,
                offset,
                tail,
                size: size as usize,
                refs: 1,
                locked: false,
            },
        )
    });
    assert!(old.is_none());
    event("new");
    ptr
}
extern "C" fn hook_dup(ptr: *mut u8) {
    ALLOCATIONS.with_borrow_mut(|allocs| {
        let allocation = allocs.get_mut(&(ptr as usize)).unwrap();
        allocation.check_guards(ptr);
        allocation.refs = allocation.refs.checked_add(1).unwrap();
    });
    event("dup");
}
extern "C" fn hook_release(ptr: *mut u8, destination: *mut u8) -> bool {
    let last = ALLOCATIONS.with_borrow_mut(|allocs| {
        let allocation = allocs.get_mut(&(ptr as usize)).unwrap();
        allocation.check_guards(ptr);
        allocation.refs = allocation.refs.checked_sub(1).unwrap();
        if allocation.refs == 0 {
            assert!(!allocation.locked, "Map must retain an owner");
            allocs.remove(&(ptr as usize))
        } else {
            None
        }
    });
    let Some(allocation) = last else {
        event("release.shared");
        return false;
    };
    assert!(!destination.is_null());
    // Move the final value into the disjoint typed destination before destroying
    // storage. There is no count in this payload and no destructor to invoke.
    unsafe {
        if allocation.size != 0 {
            std::ptr::copy_nonoverlapping(ptr.add(allocation.offset), destination, allocation.size);
        }
    }
    event("extract");
    event("destroy");
    unsafe {
        std::alloc::dealloc(ptr, allocation.layout);
    }
    event("free");
    true
}
extern "C" fn hook_get_ptr(ptr: *mut u8) -> *mut u8 {
    let offset = ALLOCATIONS.with_borrow(|allocs| {
        let allocation = &allocs[&(ptr as usize)];
        allocation.check_guards(ptr);
        assert!(allocation.locked, "Projection outside payload lock");
        allocation.offset
    });
    event("get_ptr");
    // The value's aligned storage lies between the two runtime guard words.
    unsafe { ptr.add(offset) }
}
extern "C" fn hook_lock(ptr: *mut u8) {
    ALLOCATIONS.with_borrow_mut(|allocs| {
        let allocation = allocs.get_mut(&(ptr as usize)).unwrap();
        allocation.check_guards(ptr);
        assert!(!allocation.locked, "Recursive payload lock");
        allocation.locked = true;
    });
    event("lock");
}
extern "C" fn hook_unlock(ptr: *mut u8) {
    ALLOCATIONS.with_borrow_mut(|allocs| {
        let allocation = allocs.get_mut(&(ptr as usize)).unwrap();
        allocation.check_guards(ptr);
        assert!(
            allocation.locked,
            "Unlock without a lock or after final release"
        );
        allocation.locked = false;
    });
    event("unlock");
}

fn with_runtime_engine<R>(
    ctx: &TestContext,
    hugr: &Hugr,
    run: impl FnOnce(&inkwell::execution_engine::ExecutionEngine<'_>) -> R,
) -> R {
    let emission = emit(ctx, hugr);
    emission
        .module()
        .get_function("main")
        .unwrap()
        .set_linkage(inkwell::module::Linkage::External);
    let engine = emission
        .module()
        .create_jit_execution_engine(inkwell::OptimizationLevel::None)
        .unwrap();
    let ir = emission.module().print_to_string().to_string();
    assert!(!ir.contains("cell.count"));
    assert!(!ir.contains("cell.refcount.overflow"));
    assert!(!ir.contains("cell.last"));
    for (name, address) in [
        ("test_cell_create", hook_create as *const () as usize),
        ("test_cell_dup", hook_dup as *const () as usize),
        ("test_cell_release", hook_release as *const () as usize),
        ("test_cell_get_ptr", hook_get_ptr as *const () as usize),
        ("test_cell_lock", hook_lock as *const () as usize),
        ("test_cell_unlock", hook_unlock as *const () as usize),
    ] {
        if let Some(function) = emission.module().get_function(name) {
            engine.add_global_mapping(&function, address);
        }
    }
    EVENTS.with_borrow_mut(Vec::clear);
    ALLOCATIONS.with_borrow(|allocs| assert!(allocs.is_empty()));
    let result = run(&engine);
    ALLOCATIONS.with_borrow(|allocs| assert!(allocs.is_empty()));
    result
}
fn exec_runtime_bool(ctx: &TestContext, hugr: &Hugr) -> bool {
    with_runtime_engine(ctx, hugr, |engine| {
        // This test entry has no arguments and returns a HUGR boolean.
        unsafe {
            engine
                .get_function::<unsafe extern "C" fn() -> bool>("main")
                .unwrap()
                .call()
        }
    })
}
fn exec_runtime_u64(ctx: &TestContext, hugr: &Hugr) -> u64 {
    with_runtime_engine(ctx, hugr, |engine| {
        // This test entry has no arguments and returns a 64-bit integer.
        unsafe {
            engine
                .get_function::<unsafe extern "C" fn() -> u64>("main")
                .unwrap()
                .call()
        }
    })
}

#[rstest]
fn runtime_backend_owns_count_and_lifecycle(mut exec_ctx: TestContext) {
    configure(&mut exec_ctx);
    exec_ctx.add_extensions(|b| b.add_extension(CellCodegenExtension::new(HookCodegen)));
    assert!(exec_runtime_bool(&exec_ctx, &lifecycle()));
    EVENTS.with_borrow(|events| {
        assert_eq!(
            events,
            &[
                "new",
                "dup",
                "lock",
                "get_ptr",
                "unlock",
                "lock",
                "get_ptr",
                "unlock",
                "lock",
                "get_ptr",
                "unlock",
                "release.shared",
                "extract",
                "destroy",
                "free",
            ]
        )
    });
}

#[rstest]
fn default_lock_checks_are_non_atomic(mut exec_ctx: TestContext) {
    configure(&mut exec_ctx);
    let hugr = lifecycle();
    let emission = emit(&exec_ctx, &hugr);
    let ir = emission.module().print_to_string().to_string();
    assert!(ir.contains("@malloc("));
    assert!(ir.contains("@free("));
    assert!(!ir.contains("atomic"));
    assert!(!ir.contains("@aligned_alloc("));
}

// Alias equality is exercised with a linear payload in exec_linear_nested_cell.
#[rstest]
#[case::equal_payloads(7)]
#[case::distinguishable_handles(9)]
fn eq_distinct_cells_preserves_order(mut exec_ctx: TestContext, #[case] right_value: u64) {
    configure(&mut exec_ctx);
    let ty = int_type(6);
    let graph = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_outs([bool_t()])
        .finish(|mut b| {
            let seven = b.add_load_value(ConstInt::new_u(6, 7).unwrap());
            let other = b.add_load_value(ConstInt::new_u(6, right_value).unwrap());
            let left = b.add_new_cell(seven).unwrap();
            let right = b.add_new_cell(other).unwrap();
            let (left, right, equal) = b.add_eq_cell(left, right, ty.clone()).unwrap();
            let distinct = b.add_not(equal).unwrap();
            let left = b.add_free_cell(left, ty.clone()).unwrap();
            let right = b.add_free_cell(right, ty.clone()).unwrap();
            let [left] = b
                .build_unwrap_sum(1, option_type([ty.clone()]), left)
                .unwrap();
            let [right] = b.build_unwrap_sum(1, option_type([ty]), right).unwrap();
            let left_ok = b.add_ieq(6, left, seven).unwrap();
            let right_ok = b.add_ieq(6, right, other).unwrap();
            let ordered = b.add_and(left_ok, right_ok).unwrap();
            let ok = b.add_and(distinct, ordered).unwrap();
            b.finish_hugr_with_outputs([ok]).unwrap()
        });
    assert!(exec_ctx.exec_hugr::<bool>(graph, "main"));
}

#[rstest]
fn eq_emits_no_runtime_hooks_or_payload_access(mut exec_ctx: TestContext) {
    configure(&mut exec_ctx);
    exec_ctx.add_extensions(|b| b.add_extension(CellCodegenExtension::new(HookCodegen)));
    // A nested cell is a linear payload; Eq needs no lowering of its contents.
    let ty = cell::cell_type(int_type(6));
    let handle_ty = cell::cell_type(ty.clone());
    let hugr = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_ins([handle_ty.clone(), handle_ty.clone()])
        .with_outs([handle_ty.clone(), handle_ty, bool_t()])
        .finish(|mut b| {
            let [lhs, rhs] = b.input_wires_arr();
            let (lhs, rhs, equal) = b.add_eq_cell(lhs, rhs, ty).unwrap();
            b.finish_hugr_with_outputs([lhs, rhs, equal]).unwrap()
        });
    let emission = emit(&exec_ctx, &hugr);
    let ir = emission.module().print_to_string().to_string();
    assert!(ir.contains("icmp eq ptr"));
    assert!(!ir.contains("@test_cell_"));
    assert!(!ir.contains("getelementptr"));
    assert!(!ir.contains("atomic"));
}

#[derive(Clone)]
struct TestHeap;
impl ArrayCodegen for TestHeap {
    fn emit_allocate_array<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        size: IntValue<'c>,
    ) -> Result<PointerValue<'c>> {
        let f = ctx.get_extern_func(
            "test_heap_alloc",
            ctx.llvm_ptr_type()
                .fn_type(&[size.get_type().into()], false),
        )?;
        Ok(ctx
            .builder()
            .build_call(f, &[size.into()], "")?
            .try_as_basic_value()
            .unwrap_basic()
            .into_pointer_value())
    }
    fn emit_free_array<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        ptr: PointerValue<'c>,
    ) -> Result<()> {
        hook_void(ctx, "test_heap_free", ptr)
    }
}

thread_local! { static HEAP_EVENTS: std::cell::RefCell<Vec<&'static str>> = const { std::cell::RefCell::new(Vec::new()) }; }
unsafe extern "C" {
    fn malloc(size: usize) -> *mut std::ffi::c_void;
    fn free(ptr: *mut std::ffi::c_void);
}
extern "C" fn test_heap_alloc(size: usize) -> *mut std::ffi::c_void {
    HEAP_EVENTS.with_borrow_mut(|events| events.push("allocate"));
    // Forward the emitted allocation size to the platform allocator.
    unsafe { malloc(size) }
}
extern "C" fn test_heap_free(ptr: *mut std::ffi::c_void) {
    HEAP_EVENTS.with_borrow_mut(|events| events.push("free"));
    // The lowering releases exactly the live allocation returned above.
    unsafe { free(ptr) }
}

#[rstest]
fn configured_heap_owns_allocation_and_final_free(mut exec_ctx: TestContext) {
    configure(&mut exec_ctx);
    exec_ctx.add_extensions(|b| {
        b.add_extension(CellCodegenExtension::new(DefaultCellCodegen::new(
            DefaultPreludeCodegen,
            TestHeap,
        )))
    });
    let hugr = lifecycle();
    let emission = emit(&exec_ctx, &hugr);
    emission
        .module()
        .get_function("main")
        .unwrap()
        .set_linkage(inkwell::module::Linkage::External);
    let engine = emission
        .module()
        .create_jit_execution_engine(inkwell::OptimizationLevel::None)
        .unwrap();
    engine.add_global_mapping(
        &emission.module().get_function("test_heap_alloc").unwrap(),
        test_heap_alloc as *const () as usize,
    );
    engine.add_global_mapping(
        &emission.module().get_function("test_heap_free").unwrap(),
        test_heap_free as *const () as usize,
    );
    HEAP_EVENTS.with_borrow_mut(Vec::clear);
    // main has no inputs and returns the HUGR boolean success witness.
    let result = unsafe {
        engine
            .get_function::<unsafe extern "C" fn() -> bool>("main")
            .unwrap()
            .call()
    };
    assert!(result);
    HEAP_EVENTS.with_borrow(|events| assert_eq!(events, &["allocate", "free"]));
}

// Stack storage avoids leaking a heap allocation when the panic test jumps out.
#[derive(Clone)]
struct PanicHeap {
    fail: bool,
}
impl ArrayCodegen for PanicHeap {
    fn emit_allocate_array<'c, H: HugrView<Node = Node>>(
        &self,
        ctx: &mut EmitFuncContext<'c, '_, H>,
        size: IntValue<'c>,
    ) -> Result<PointerValue<'c>> {
        if self.fail {
            return Ok(ctx.llvm_ptr_type().const_null());
        }
        Ok(ctx
            .builder()
            .build_array_alloca(ctx.iw_context().i64_type(), size, "test.storage")?)
    }
    fn emit_free_array<'c, H: HugrView<Node = Node>>(
        &self,
        _ctx: &mut EmitFuncContext<'c, '_, H>,
        _ptr: PointerValue<'c>,
    ) -> Result<()> {
        Ok(())
    }
}

#[derive(Clone, Copy)]
enum Failure {
    DoubleLock,
    UnmatchedUnlock,
    Allocation,
    RefcountOverflow,
}

#[rstest]
#[case(Failure::DoubleLock, "Cell is already locked")]
#[case(Failure::UnmatchedUnlock, "Cell is not locked")]
#[case(Failure::Allocation, "Cell allocation failed")]
#[case(Failure::RefcountOverflow, "Cell reference count overflow")]
fn cell_errors_panic(mut exec_ctx: TestContext, #[case] failure: Failure, #[case] message: &str) {
    use hugr::llvm::emit::test::PanicTestPreludeCodegen;

    configure(&mut exec_ctx);
    exec_ctx.add_extensions(move |b| {
        b.add_prelude_extensions(PanicTestPreludeCodegen)
            .simple_extension_op::<CellOpDef>(move |ctx, args, _| {
                let op = CellOp::from_extension_op(args.node().as_ref())?;
                let cg = DefaultCellCodegen::new(
                    PanicTestPreludeCodegen,
                    PanicHeap {
                        fail: matches!(failure, Failure::Allocation),
                    },
                );
                if op.def != CellOpDef::New {
                    return emit_cell_op(&cg, ctx, op, args.inputs, args.outputs);
                }
                let ptr = cg.emit_new(ctx, args.inputs[0])?;
                match failure {
                    Failure::DoubleLock => {
                        cg.emit_lock(ctx, ptr)?;
                        cg.emit_lock(ctx, ptr)?;
                    }
                    Failure::UnmatchedUnlock => cg.emit_unlock(ctx, ptr)?,
                    Failure::Allocation => {}
                    Failure::RefcountOverflow => {
                        let ty = args.inputs[0].get_type();
                        let (count, _) = counted_fields(ctx, ptr, ty)?;
                        ctx.builder()
                            .build_store(count, ctx.iw_context().i64_type().const_all_ones())?;
                        cg.emit_dup(ctx, ptr, ty)?;
                    }
                }
                args.outputs.finish(ctx.builder(), [ptr.into()])
            })
    });
    assert_eq!(exec_ctx.exec_hugr_panicking(lifecycle(), "main"), message);
}

#[rstest]
fn reentrant_map_access_panics(mut exec_ctx: TestContext) {
    use hugr::llvm::emit::test::PanicTestPreludeCodegen;
    configure(&mut exec_ctx);
    exec_ctx.add_extensions(|b| {
        b.add_prelude_extensions(PanicTestPreludeCodegen)
            .add_extension(CellCodegenExtension::new(DefaultCellCodegen::new(
                PanicTestPreludeCodegen,
                PanicHeap { fail: false },
            )))
    });
    let int = int_type(6);
    let cell_ty = cell::cell_type(int.clone());
    let hugr = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .finish(|mut b| {
            let mut mb = b.module_root_builder();
            let mut callback = mb
                .define_function(
                    "reenter",
                    Signature::new_endo([int.clone(), cell_ty.clone()]),
                )
                .unwrap();
            let [value, alias] = callback.input_wires_arr();
            let (alias, _) = callback.add_read_cell(alias, int.clone()).unwrap();
            let callback = callback.finish_with_outputs([value, alias]).unwrap();
            let function = b.load_func(callback.handle(), &[]).unwrap();
            let value = b.add_load_value(ConstInt::new_u(6, 42).unwrap());
            let handle = b.add_new_cell(value).unwrap();
            let (handle, alias) = b.add_dup_cell(handle, int.clone()).unwrap();
            let (handle, aliases) = b
                .add_map_cell(handle, function, int.clone(), [alias], [cell_ty])
                .unwrap();
            let a = b.add_free_cell(handle, int.clone()).unwrap();
            let c = b.add_free_cell(aliases[0], int).unwrap();
            b.set_order(&a.node(), &c.node());
            b.finish_hugr_with_outputs([]).unwrap()
        });
    assert_eq!(
        exec_ctx.exec_hugr_panicking(hugr, "main"),
        "Cell is already locked"
    );
}
