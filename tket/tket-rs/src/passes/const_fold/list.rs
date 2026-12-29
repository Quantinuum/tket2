//! Folding definitions for list operations.
use std::sync::Weak;
use strum::IntoEnumIterator;
use hugr::extension::prelude::{
    ConstUsize, const_fail, const_none, const_ok, const_ok_tuple, const_some,
};
use hugr::extension::{Extension, ConstFold, ConstFoldResult, OpDef, simple_op::MakeExtensionOp};
use hugr::types::{Type, type_param::TypeArg};
use hugr::{IncomingPort, ops::Value, utils::sorted_consts};
use hugr::std_extensions::collections::list::{ListOp, ListValue, EXTENSION_ID};

pub(crate) fn add_impls(ext: &mut Extension, w: &Weak<Extension>) {
    assert_eq!(ext.name(), &EXTENSION_ID);
    for op in ListOp::iter() {
        let op_arc = ext.remove_op(op.op_id()).unwrap();
        let op_def = ext
            .add_op(
                op_arc.name().clone(),
                op_arc.description().to_string(),
                op_arc.signature_func().clone(),
                w,
            )
            .expect("Extension cannot contain OpDef as we just removed it");
        set_fold(&op, op_def);
    }
}


fn set_fold(op: &ListOp, def: &mut OpDef) {
    match op {
        ListOp::pop => def.set_constant_folder(PopFold),
        ListOp::push => def.set_constant_folder(PushFold),
        ListOp::get => def.set_constant_folder(GetFold),
        ListOp::set => def.set_constant_folder(SetFold),
        ListOp::insert => def.set_constant_folder(InsertFold),
        ListOp::length => def.set_constant_folder(LengthFold),
        // We could just return here, but we'll fail fast if the extension is updated
        _ => panic!("Unknown list op {op:?}"),
    }
}

pub struct PopFold;

impl ConstFold for PopFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [list]: [&Value; 1] = sorted_consts(consts).try_into().ok()?;
        let list: &ListValue = list.get_custom_value()?;
        let elem_ty = list.get_element_type().clone();
        let mut list = list.get_contents().to_vec();

        let popped = match list.pop() {
            Some(elem) => const_some(elem),
            None => const_none([elem_ty.clone()]),
        };
        Some(vec![
            (0.into(), ListValue::new(elem_ty, list).into()),
            (1.into(), popped),
        ])
    }
}

pub struct PushFold;

impl ConstFold for PushFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [list, elem]: [&Value; 2] = sorted_consts(consts).try_into().ok()?;
        let list: &ListValue = list.get_custom_value()?;
        let elem_ty = list.get_element_type().clone();
        let mut contents = list.get_contents().to_vec();
        contents.push(elem.clone());

        Some(vec![(0.into(), ListValue::new(elem_ty, contents).into())])
    }
}

pub struct GetFold;

impl ConstFold for GetFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [list, index]: [&Value; 2] = sorted_consts(consts).try_into().ok()?;
        let list: &ListValue = list.get_custom_value()?;
        let index: &ConstUsize = index.get_custom_value()?;
        let idx = index.value() as usize;

        match list.get_contents().get(idx) {
            Some(elem) => Some(vec![(0.into(), const_some(elem.clone()))]),
            None => Some(vec![(
                0.into(),
                const_none([list.get_element_type().clone()]),
            )]),
        }
    }
}

pub struct SetFold;

impl ConstFold for SetFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [list, idx, elem]: [&Value; 3] = sorted_consts(consts).try_into().ok()?;
        let list: &ListValue = list.get_custom_value()?;

        let idx: &ConstUsize = idx.get_custom_value()?;
        let idx = idx.value() as usize;
        let elem_ty = list.get_element_type().clone();
        let mut contents = list.get_contents().to_vec();
        let mut elem = elem.clone();
        let res_elem: Value = match contents.get_mut(idx) {
            Some(old_elem) => {
                std::mem::swap(old_elem, &mut elem);
                const_ok(elem, [elem_ty.clone()])
            }
            None => const_fail(elem, [elem_ty.clone()]),
        };
        Some(vec![
            (0.into(), ListValue::new(elem_ty, contents).into()),
            (1.into(), res_elem),
        ])
    }
}

pub struct InsertFold;

impl ConstFold for InsertFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [list, idx, elem]: [&Value; 3] = sorted_consts(consts).try_into().ok()?;
        let list: &ListValue = list.get_custom_value()?;

        let idx: &ConstUsize = idx.get_custom_value()?;
        let idx = idx.value() as usize;

        let elem_ty = list.get_element_type().clone();
        let mut contents = list.get_contents().to_vec();

        let elem = elem.clone();
        let res_elem: Value = if contents.len() > idx {
            contents.insert(idx, elem);
            const_ok_tuple([], [elem_ty.clone()])
        } else {
            const_fail(elem, [Type::UNIT])
        };
        Some(vec![
            (0.into(), ListValue::new(elem_ty, contents).into()),
            (1.into(), res_elem),
        ])
    }
}

pub struct LengthFold;

impl ConstFold for LengthFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [list]: [&Value; 1] = sorted_consts(consts).try_into().ok()?;
        let list: &ListValue = list.get_custom_value()?;
        let len = list.get_contents().len();

        Some(vec![(0.into(), ConstUsize::new(len as u64).into())])
    }
}

#[cfg(test)]
mod test {
    use hugr::extension::prelude::{
        ConstUsize, const_fail_tuple, const_none, const_ok_tuple, const_some_tuple, usize_t,
    };
    use hugr::extension::simple_op::MakeOpDef;
    use hugr::ops::{OpTrait, Value, constant::CustomSerialized};
    use hugr::std_extensions::collections::list::{ListOp, ListValue};
    use hugr::types::{Type, TypeRow};
    use hugr::{IncomingPort, PortIndex, type_row};
    use itertools::Itertools;
    use rstest::rstest;
    use strum::IntoEnumIterator;

    /// Values used in the `list_fold` test cases.
    #[derive(Debug, Clone, PartialEq, Eq)]
    enum TestVal {
        Idx(usize),
        List(Vec<usize>),
        Elem(usize),
        Some(Vec<TestVal>),
        None(TypeRow),
        Ok(Vec<TestVal>, TypeRow),
        Err(TypeRow, Vec<TestVal>),
    }

    impl TestVal {
        fn to_value(&self) -> Value {
            match self {
                TestVal::Idx(i) => Value::extension(ConstUsize::new(*i as u64)),
                TestVal::Elem(e) => Value::extension(ConstUsize::new(*e as u64)),
                TestVal::List(l) => {
                    let elems = l
                        .iter()
                        .map(|&i| Value::extension(ConstUsize::new(i as u64)))
                        .collect_vec();
                    Value::extension(ListValue::new(usize_t(), elems))
                }
                TestVal::Some(l) => {
                    let elems = l.iter().map(TestVal::to_value);
                    const_some_tuple(elems)
                }
                TestVal::None(tr) => const_none(tr.clone()),
                TestVal::Ok(l, tr) => {
                    let elems = l.iter().map(TestVal::to_value);
                    const_ok_tuple(elems, tr.clone())
                }
                TestVal::Err(tr, l) => {
                    let elems = l.iter().map(TestVal::to_value);
                    const_fail_tuple(elems, tr.clone())
                }
            }
        }
    }

    #[rstest]
    #[case::pop(ListOp::pop, &[TestVal::List(vec![77,88, 42])], &[TestVal::List(vec![77,88]), TestVal::Some(vec![TestVal::Elem(42)])])]
    #[case::pop_empty(ListOp::pop, &[TestVal::List(vec![])], &[TestVal::List(vec![]), TestVal::None(vec![usize_t()].into())])]
    #[case::push(ListOp::push, &[TestVal::List(vec![77,88]), TestVal::Elem(42)], &[TestVal::List(vec![77,88,42])])]
    #[case::set(ListOp::set, &[TestVal::List(vec![77,88,42]), TestVal::Idx(1), TestVal::Elem(99)], &[TestVal::List(vec![77,99,42]), TestVal::Ok(vec![TestVal::Elem(88)], vec![usize_t()].into())])]
    #[case::set_invalid(ListOp::set, &[TestVal::List(vec![77,88,42]), TestVal::Idx(123), TestVal::Elem(99)], &[TestVal::List(vec![77,88,42]), TestVal::Err(vec![usize_t()].into(), vec![TestVal::Elem(99)])])]
    #[case::get(ListOp::get, &[TestVal::List(vec![77,88,42]), TestVal::Idx(1)], &[TestVal::Some(vec![TestVal::Elem(88)])])]
    #[case::get_invalid(ListOp::get, &[TestVal::List(vec![77,88,42]), TestVal::Idx(99)], &[TestVal::None(vec![usize_t()].into())])]
    #[case::insert(ListOp::insert, &[TestVal::List(vec![77,88,42]), TestVal::Idx(1), TestVal::Elem(99)], &[TestVal::List(vec![77,99,88,42]), TestVal::Ok(vec![], vec![usize_t()].into())])]
    #[case::insert_invalid(ListOp::insert, &[TestVal::List(vec![77,88,42]), TestVal::Idx(52), TestVal::Elem(99)], &[TestVal::List(vec![77,88,42]), TestVal::Err(type_row![Type::UNIT], vec![TestVal::Elem(99)])])]
    #[case::length(ListOp::length, &[TestVal::List(vec![77,88,42])], &[TestVal::Elem(3)])]
    fn list_fold(#[case] op: ListOp, #[case] inputs: &[TestVal], #[case] outputs: &[TestVal]) {
        let consts: Vec<_> = inputs
            .iter()
            .enumerate()
            .map(|(i, x)| (i.into(), x.to_value()))
            .collect();

        let res = op
            .with_type(usize_t())
            .to_extension_op()
            .unwrap()
            .constant_fold(&consts)
            .unwrap();

        for (i, expected) in outputs.iter().enumerate() {
            let expected = expected.to_value();
            let res_val = res
                .iter()
                .find(|(port, _)| port.index() == i)
                .unwrap()
                .1
                .clone();

            assert_eq!(res_val, expected);
        }
    }

    /// Check that opaque constants don't cause panics when they fail to be folded.
    #[rstest]
    fn list_opaque_fold() {
        for opdef in ListOp::iter() {
            let op = opdef.with_type(usize_t());
            let optype = op.clone().to_extension_op().unwrap();
            let sig = optype.dataflow_signature().unwrap();

            let consts: Vec<_> = sig
                .input
                .iter()
                .enumerate()
                .map(|(i, typ)| {
                    let port: IncomingPort = i.into();
                    let val = Value::extension(CustomSerialized::new(
                        typ.clone(),
                        format!("opaque{i}").into(),
                    ));
                    (port, val)
                })
                .collect();

            let res = op.to_extension_op().unwrap().constant_fold(&consts);

            // Nothing got folded.
            assert_eq!(
                res,
                None,
                "folding should fail on opaque constants for {}",
                opdef.opdef_id()
            );
        }
    }
}
