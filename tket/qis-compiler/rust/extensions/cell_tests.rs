use super::*;
use crate::hugr;
use hugr::builder::{Dataflow, DataflowHugr, DataflowSubContainer, HugrBuilder};
use hugr::extension::prelude::{UnwrapBuilder, bool_t, option_type};
use hugr::llvm::emit::{EmitDebugInfo, Namer, test::SimpleHugrConfig};
use hugr::llvm::inkwell::{self, context::Context, module::Module};
use hugr::llvm::utils::{IntOpBuilder, LogicOpBuilder};
use hugr::std_extensions::arithmetic::int_types::{ConstInt, int_type};
use hugr::types::{Signature, Type};
use std::{
    cell::{Cell, RefCell},
    collections::HashSet,
    ffi::c_void,
    rc::Rc,
};
use tket::extension::cell::{self, CellOpBuilder};
use tket::extension::measurement::measurement_type;

fn emit<'c>(ctx: &'c Context, platform: QSystemPlatform, mut graph: Hugr) -> Module<'c> {
    crate::process_hugr(platform, &mut graph).unwrap();
    let (module, _) = crate::get_hugr_llvm_module(
        ctx,
        Rc::new(Namer::new("", false)),
        &graph,
        "cell",
        Rc::new(codegen_extensions(platform)),
        EmitDebugInfo::Exclude,
    )
    .unwrap();
    module.verify().unwrap();
    module
        .get_function("main")
        .unwrap()
        .set_linkage(inkwell::module::Linkage::External);
    module
}

#[rstest::rstest]
#[case::measurement(measurement_type(), 1)]
#[case::tuple(Type::new_tuple([measurement_type(), bool_t(), measurement_type()]), 2)]
fn prepare_measurement_cell_read_and_write(
    #[case] payload: Type,
    #[case] future_count: usize,
    #[values(QSystemPlatform::Sol, QSystemPlatform::Helios)] platform: QSystemPlatform,
) {
    use hugr::HugrView;
    use tket_qsystem::extension::futures::{FutureOp, FutureOpDef};

    let handle = cell::cell_type(payload.clone());
    let mut graph = SimpleHugrConfig::new()
        .with_ins([handle.clone(), payload.clone()])
        .with_outs([handle, payload.clone()])
        .finish(|mut b| {
            let [cell, replacement] = b.input_wires_arr();
            let (cell, copied) = b.add_read_cell(cell, payload).unwrap();
            let updated = b.add_write_cell(cell, replacement).unwrap();
            b.finish_hugr_with_outputs([updated, copied]).unwrap()
        });
    crate::process_hugr(platform, &mut graph).unwrap();
    graph.validate().unwrap();

    // Read must retain each copied future, and Write must release each
    // overwritten future, including those nested in a tuple.
    for expected in [FutureOpDef::Dup, FutureOpDef::Free] {
        let count = graph
            .nodes()
            .filter_map(|n| graph.get_optype(n).cast::<FutureOp>())
            .filter(|op| op.op == expected)
            .count();
        assert_eq!(count, future_count, "{expected:?}");
    }
}

#[rstest::rstest]
fn prepare_generic_measurement_cell_read_and_write(
    #[values(QSystemPlatform::Sol, QSystemPlatform::Helios)] platform: QSystemPlatform,
) {
    use hugr::HugrView;
    use hugr::types::{PolyFuncType, TypeBound};
    let pair = |ty| Type::new_tuple([measurement_type(), ty]);
    let sig = |ty: Type| {
        Signature::new(
            [cell::cell_type(ty.clone()), ty.clone()],
            [cell::cell_type(ty.clone()), ty],
        )
    };
    let payload = pair(bool_t());
    let mut graph = SimpleHugrConfig::new()
        .with_ins([cell::cell_type(payload.clone()), payload.clone()])
        .with_outs([cell::cell_type(payload.clone()), payload])
        .finish(|mut b| {
            let tv = Type::new_var_use(0, TypeBound::Copyable);
            let generic = pair(tv);
            let mut module = b.module_root_builder();
            let mut function = module
                .define_function(
                    "read_and_write",
                    PolyFuncType::new([TypeBound::Copyable.into()], sig(generic.clone())),
                )
                .unwrap();
            let [arg, replacement] = function.input_wires_arr();
            let (cell, copied) = function.add_read_cell(arg, generic).unwrap();
            let cell = function.add_write_cell(cell, replacement).unwrap();
            let func = function.finish_with_outputs([cell, copied]).unwrap();
            let result = b
                .call(func.handle(), &[bool_t().into()], b.input_wires())
                .unwrap();
            b.finish_hugr_with_outputs(result.outputs()).unwrap()
        });
    graph.validate().unwrap();
    crate::process_hugr(platform, &mut graph).unwrap();
    graph.validate().unwrap();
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
            let p = b.add_new_cell(one).unwrap();
            let (a, other) = b.add_dup_cell(p, ty.clone()).unwrap();
            let (a, other, same) = b.add_eq_cell(a, other, ty.clone()).unwrap();
            let a = b.add_write_cell(a, two).unwrap();
            let (a, read) = b.add_read_cell(a, ty.clone()).unwrap();
            let (a, old) = b.add_swap_cell(a, three).unwrap();
            let none = b.add_free_cell(a, ty.clone()).unwrap();
            b.build_unwrap_sum::<0>(0, option_type([ty.clone()]), none)
                .unwrap();
            let some = b.add_free_cell(other, ty.clone()).unwrap();
            b.set_order(&none.node(), &some.node());
            let [last] = b.build_unwrap_sum(1, option_type([ty]), some).unwrap();
            let read_ok = b.add_ieq(6, read, two).unwrap();
            let old_ok = b.add_ieq(6, old, two).unwrap();
            let last_ok = b.add_ieq(6, last, three).unwrap();
            let ok = b.add_and(read_ok, old_ok).unwrap();
            let ok = b.add_and(ok, last_ok).unwrap();
            let ok = b.add_and(ok, same).unwrap();
            b.finish_hugr_with_outputs([ok]).unwrap()
        })
}

unsafe extern "C" {
    fn malloc(size: usize) -> *mut c_void;
    fn free(ptr: *mut c_void);
}

thread_local! {
    static LIVE: RefCell<HashSet<*mut c_void>> = RefCell::default();
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

extern "C" fn heap_alloc(size: u64) -> *mut c_void {
    let ptr = unsafe { malloc(usize::try_from(size).unwrap()) };
    assert!(!ptr.is_null());
    LIVE.with_borrow_mut(|live| assert!(live.insert(ptr)));
    ALLOCATIONS.set(ALLOCATIONS.get() + 1);
    ptr
}

unsafe extern "C" fn heap_free(ptr: *mut c_void) {
    LIVE.with_borrow_mut(|live| assert!(live.remove(&ptr), "free of unknown cell"));
    unsafe { free(ptr) };
}

extern "C" fn fail_allocation(_: u64) -> *mut c_void {
    std::ptr::null_mut()
}

unsafe extern "C" fn runtime_panic(code: u32, message: *const u8) {
    // QIS strings have a byte length followed by the tagged message, without NUL.
    let bytes = unsafe { std::slice::from_raw_parts(message.add(1), usize::from(*message)) };
    eprintln!("cell panic {code}: {}", String::from_utf8_lossy(bytes));
    std::process::exit(86);
}

fn execute(module: &Module<'_>, allocate: extern "C" fn(u64) -> *mut c_void) -> bool {
    let engine = module
        .create_jit_execution_engine(inkwell::OptimizationLevel::None)
        .unwrap();
    for (name, address) in [
        ("heap_alloc", allocate as *const () as usize),
        ("heap_free", heap_free as *const () as usize),
        ("panic", runtime_panic as *const () as usize),
    ] {
        if let Some(function) = module.get_function(name) {
            engine.add_global_mapping(&function, address);
        }
    }
    unsafe {
        engine
            .get_function::<unsafe extern "C" fn() -> bool>("main")
            .unwrap()
            .call()
    }
}

fn assert_executes(module: &Module<'_>, expected_allocations: usize) {
    ALLOCATIONS.set(0);
    assert!(execute(module, heap_alloc));
    assert_eq!(ALLOCATIONS.get(), expected_allocations);
    LIVE.with_borrow(|live| assert!(live.is_empty(), "leaked cell"));
}

#[test]
fn cell_lifecycle_uses_configured_heap_and_panic() {
    assert!(has_compatible_extension(&cell::EXTENSION_ID, &cell::VERSION.to_string()).unwrap());
    for platform in [QSystemPlatform::Sol, QSystemPlatform::Helios] {
        let ctx = Context::create();
        let module = emit(&ctx, platform, lifecycle());
        for symbol in ["heap_alloc", "heap_free", "panic"] {
            assert!(module.get_function(symbol).is_some(), "missing {symbol}");
        }
        for symbol in [
            "malloc",
            "free",
            "___ptr_create",
            "___ptr_inc_refcount",
            "___ptr_lock",
            "___ptr_unlock",
        ] {
            assert!(module.get_function(symbol).is_none(), "unexpected {symbol}");
        }
        let ir = module.print_to_string().to_string();
        assert!(
            ir.contains("i32 1002"),
            "cell errors use the normal QIS signal offset"
        );
        assert!(!ir.contains("atomic"));
        assert_executes(&module, 1);
    }
}

fn mapped(reenter: bool) -> Hugr {
    let ty = int_type(6);
    let cell_ty = cell::cell_type(ty.clone());
    SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_outs([bool_t()])
        .finish(|mut b| {
            let mut mb = b.module_root_builder();
            let mut cb = mb
                .define_function("update", Signature::new_endo([ty.clone(), cell_ty.clone()]))
                .unwrap();
            let [value, alias] = cb.input_wires_arr();
            let alias = if reenter {
                cb.add_read_cell(alias, ty.clone()).unwrap().0
            } else {
                let (alias, extra) = cb.add_dup_cell(alias, ty.clone()).unwrap();
                cb.add_free_cell(extra, ty.clone()).unwrap();
                alias
            };
            let one = cb.add_load_value(ConstInt::new_u(6, 1).unwrap());
            let value = cb.add_iadd(6, value, one).unwrap();
            let cb = cb.finish_with_outputs([value, alias]).unwrap();
            let f = b.load_func(cb.handle(), &[]).unwrap();
            let initial = b.add_load_value(ConstInt::new_u(6, 41).unwrap());
            let p = b.add_new_cell(initial).unwrap();
            let (p, alias) = b.add_dup_cell(p, ty.clone()).unwrap();
            let (p, extras) = b
                .add_map_cell(p, f, ty.clone(), [alias], [cell_ty])
                .unwrap();
            let a = b.add_free_cell(p, ty.clone()).unwrap();
            let last = b.add_free_cell(extras[0], ty.clone()).unwrap();
            if reenter {
                // Both Free results are unused. Preparation must still run the
                // Map callback and report its reentrant access at runtime.
                let ok = b.add_load_value(hugr::ops::Value::true_val());
                return b.finish_hugr_with_outputs([ok]).unwrap();
            }
            b.set_order(&a.node(), &last.node());
            let [value] = b.build_unwrap_sum(1, option_type([ty]), last).unwrap();
            let expected = b.add_load_value(ConstInt::new_u(6, 42).unwrap());
            let ok = b.add_ieq(6, value, expected).unwrap();
            b.finish_hugr_with_outputs([ok]).unwrap()
        })
}

#[test]
fn cell_map_can_duplicate_and_release_an_alias() {
    let ctx = Context::create();
    let module = emit(&ctx, QSystemPlatform::Helios, mapped(false));
    assert_executes(&module, 1);
}

#[test]
fn cell_errors_use_runtime_panic() {
    const ENV: &str = "TKET_DEFAULT_CELL_PANIC_CASE";
    if let Ok(case) = std::env::var(ENV) {
        let ctx = Context::create();
        let (graph, allocate): (_, extern "C" fn(u64) -> *mut c_void) = match case.as_str() {
            "allocation" => (lifecycle(), fail_allocation),
            "reentrant" => (mapped(true), heap_alloc),
            _ => panic!("unknown panic case {case}"),
        };
        let module = emit(&ctx, QSystemPlatform::Helios, graph);
        execute(&module, allocate);
        panic!("expected non-returning runtime panic");
    }
    for (case, message) in [
        ("allocation", "Cell allocation failed"),
        ("reentrant", "Cell is already locked"),
    ] {
        let out = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "extensions::cell_tests::cell_errors_use_runtime_panic",
                "--nocapture",
            ])
            .env(ENV, case)
            .output()
            .unwrap();
        assert_eq!(
            out.status.code(),
            Some(86),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        assert!(
            String::from_utf8_lossy(&out.stderr)
                .contains(&format!("cell panic 1002: EXIT:INT:{message}")),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
    }
}

#[test]
fn cell_final_release_recovers_linear_payload() {
    let ty = int_type(6);
    let inner_ty = cell::cell_type(ty.clone());
    let graph = SimpleHugrConfig::new()
        .with_extensions(REGISTRY.to_owned())
        .with_outs([bool_t()])
        .finish(|mut b| {
            let value = b.add_load_value(ConstInt::new_u(6, 42).unwrap());
            let inner = b.add_new_cell(value).unwrap();
            let outer = b.add_new_cell(inner).unwrap();
            let outer = b.add_free_cell(outer, inner_ty.clone()).unwrap();
            let [inner] = b
                .build_unwrap_sum(1, option_type([inner_ty]), outer)
                .unwrap();
            let inner = b.add_free_cell(inner, ty.clone()).unwrap();
            let [restored] = b.build_unwrap_sum(1, option_type([ty]), inner).unwrap();
            let ok = b.add_ieq(6, value, restored).unwrap();
            b.finish_hugr_with_outputs([ok]).unwrap()
        });
    let ctx = Context::create();
    let module = emit(&ctx, QSystemPlatform::Helios, graph);
    assert_executes(&module, 2);
}
