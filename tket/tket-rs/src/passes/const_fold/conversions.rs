use std::sync::Weak;

use hugr::IncomingPort;
use hugr::extension::prelude::{ConstError, ConstString, ConstUsize, const_ok, error_type};
use hugr::extension::{ConstFold, ConstFoldResult, OpDef, Extension, simple_op::MakeExtensionOp};
use hugr::ops::{Value, constant::get_single_input_value};
use hugr::std_extensions::arithmetic::float_types::ConstF64;
use hugr::std_extensions::arithmetic::int_types::{INT_TYPES,ConstInt, get_log_width};
use hugr::types::{ConstTypeError, TypeArg};
use hugr::std_extensions::arithmetic::conversions::{ConvertOpDef, EXTENSION_ID};
use strum::IntoEnumIterator;

pub(crate) fn add_impls(ext: &mut Extension, w: &Weak<Extension>) {
    assert_eq!(ext.name(), &EXTENSION_ID);
    for op in ConvertOpDef::iter() {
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


fn set_fold(op: &ConvertOpDef, def: &mut OpDef) {
    use ConvertOpDef::*;

    match op {
        trunc_u => def.set_constant_folder(TruncU),
        trunc_s => def.set_constant_folder(TruncS),
        convert_u => def.set_constant_folder(ConvertU),
        convert_s => def.set_constant_folder(ConvertS),
        itobool => def.set_constant_folder(IToBool),
        ifrombool => def.set_constant_folder(IFromBool),
        itostring_u => def.set_constant_folder(IToStringU),
        itostring_s => def.set_constant_folder(IToStringS),
        itousize => def.set_constant_folder(IToUsize),
        ifromusize => def.set_constant_folder(IFromUsize),
        bytecast_float64_to_int64 | bytecast_int64_to_float64 => (), // We don't have constant folders for bytecasting yet
        // We could just return here, but we'll fail fast if the extension is updated
        _ => panic!("Unknown conversion op {op:?}"),
    }
}

fn fold_trunc(
    type_args: &[TypeArg],
    consts: &[(IncomingPort, Value)],
    convert: impl Fn(f64, u8) -> Result<Value, ConstTypeError>,
) -> ConstFoldResult {
    let f: &ConstF64 = get_single_input_value(consts)?;
    let f = f.value();
    let [arg] = type_args else {
        return None;
    };
    let log_width = get_log_width(arg).ok()?;
    let int_type = INT_TYPES[log_width as usize].clone();
    let err_value = || {
        ConstError {
            signal: 0,
            message: "Can't truncate non-finite float".to_string(),
        }
        .as_either([int_type.clone()])
    };
    let out_const: Value = if f.is_finite() {
        let cv = convert(f, log_width);
        if let Ok(cv) = cv {
            const_ok(cv, [error_type()])
        } else {
            err_value()
        }
    } else {
        err_value()
    };

    Some(vec![(0.into(), out_const)])
}

struct TruncU;

impl ConstFold for TruncU {
    fn fold(&self, type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        fold_trunc(type_args, consts, |f, log_width| {
            ConstInt::new_u(log_width, f.trunc() as u64).map(Into::into)
        })
    }
}

struct TruncS;

impl ConstFold for TruncS {
    fn fold(&self, type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        fold_trunc(type_args, consts, |f, log_width| {
            ConstInt::new_s(log_width, f.trunc() as i64).map(Into::into)
        })
    }
}

struct ConvertU;

impl ConstFold for ConvertU {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let u: &ConstInt = get_single_input_value(consts)?;
        let f = u.value_u() as f64;
        Some(vec![(0.into(), ConstF64::new(f).into())])
    }
}

struct ConvertS;

impl ConstFold for ConvertS {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let u: &ConstInt = get_single_input_value(consts)?;
        let f = u.value_s() as f64;
        Some(vec![(0.into(), ConstF64::new(f).into())])
    }
}

struct IToBool;

impl ConstFold for IToBool {
    fn fold(&self, type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        if !type_args.is_empty() {
            return None;
        }
        let n0: &ConstInt = get_single_input_value(consts)?;
        if n0.log_width() != 0 {
            None
        } else {
            Some(vec![(0.into(), Value::from_bool(n0.value_u() == 1))])
        }
    }
}

struct IFromBool;

impl ConstFold for IFromBool {
    fn fold(&self, type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        if !type_args.is_empty() {
            return None;
        }
        let [(_, b0)] = consts else {
            return None;
        };
        let b0 = if b0 == &Value::true_val() {
            true
        } else if b0 == &Value::false_val() {
            false
        } else {
            return None;
        };
        Some(vec![(
            0.into(),
            Value::extension(ConstInt::new_u(0, u64::from(b0)).unwrap()),
        )])
    }
}

struct IToStringU;

impl ConstFold for IToStringU {
    fn fold(&self, type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [arg] = type_args else {
            return None;
        };
        let logwidth: u8 = get_log_width(arg).ok()?;
        let n0: &ConstInt = get_single_input_value(consts)?;
        if n0.log_width() == logwidth {
            Some(vec![(
                0.into(),
                Value::extension(ConstString::new(n0.value_u().to_string())),
            )])
        } else {
            None
        }
    }
}

struct IToStringS;

impl ConstFold for IToStringS {
    fn fold(&self, type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [arg] = type_args else {
            return None;
        };
        let logwidth: u8 = get_log_width(arg).ok()?;
        let n0: &ConstInt = get_single_input_value(consts)?;
        if n0.log_width() == logwidth {
            Some(vec![(
                0.into(),
                Value::extension(ConstString::new(n0.value_s().to_string())),
            )])
        } else {
            None
        }
    }
}

struct IToUsize;

impl ConstFold for IToUsize {
    fn fold(&self, type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        if !type_args.is_empty() {
            return None;
        }
        let n0: &ConstInt = get_single_input_value(consts)?;
        if n0.log_width() == 6 {
            Some(vec![(
                0.into(),
                Value::extension(ConstUsize::new(n0.value_u())),
            )])
        } else {
            None
        }
    }
}

struct IFromUsize;

impl ConstFold for IFromUsize {
    fn fold(&self, type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        if !type_args.is_empty() {
            return None;
        }
        let n0: &ConstUsize = get_single_input_value(consts)?;
        Some(vec![(
            0.into(),
            Value::extension(ConstInt::new_u(6, n0.value()).unwrap()),
        )])
    }
}

#[cfg(test)]
mod test {

    use hugr::IncomingPort;
    use hugr::extension::prelude::ConstUsize;
    use hugr::extension::simple_op::{MakeOpDef, MakeRegisteredOp};
    use hugr::ops::{OpTrait, OpType, Value, constant::CustomSerialized};
    use hugr::std_extensions::arithmetic::conversions::{ConvertOpDef, ConvertOpType};
    use hugr::std_extensions::arithmetic::int_types::ConstInt;
    use rstest::rstest;

    use strum::IntoEnumIterator;

    #[rstest]
    #[case::itobool_false(ConvertOpDef::itobool.without_log_width(), &[ConstInt::new_u(0, 0).unwrap().into()], &[Value::false_val()])]
    #[case::itobool_true(ConvertOpDef::itobool.without_log_width(), &[ConstInt::new_u(0, 1).unwrap().into()], &[Value::true_val()])]
    #[case::ifrombool_false(ConvertOpDef::ifrombool.without_log_width(), &[Value::false_val()], &[ConstInt::new_u(0, 0).unwrap().into()])]
    #[case::ifrombool_true(ConvertOpDef::ifrombool.without_log_width(), &[Value::true_val()], &[ConstInt::new_u(0, 1).unwrap().into()])]
    #[case::itousize(ConvertOpDef::itousize.without_log_width(), &[ConstInt::new_u(6, 42).unwrap().into()], &[ConstUsize::new(42).into()])]
    #[case::ifromusize(ConvertOpDef::ifromusize.without_log_width(), &[ConstUsize::new(42).into()], &[ConstInt::new_u(6, 42).unwrap().into()])]
    fn convert_fold(
        #[case] op: ConvertOpType,
        #[case] inputs: &[Value],
        #[case] outputs: &[Value],
    ) {
        let consts: Vec<(IncomingPort, Value)> = inputs
            .iter()
            .enumerate()
            .map(|(i, v)| (i.into(), v.clone()))
            .collect();

        let res = op
            .to_extension_op()
            .unwrap()
            .constant_fold(&consts)
            .unwrap();

        for (i, expected) in outputs.iter().enumerate() {
            let res_val: &Value = &res.get(i).unwrap().1;

            assert_eq!(res_val, expected);
        }
    }

    /// Check that opaque constants don't cause panics when they fail to be folded.
    #[rstest]
    fn convert_opaque_fold() {
        for opdef in ConvertOpDef::iter() {
            let requires_log_width = !opdef
                .signature()
                .poly_func_type()
                .unwrap()
                .params()
                .is_empty();

            let op = if requires_log_width {
                opdef.with_log_width(5)
            } else {
                opdef.without_log_width()
            };
            let optype = OpType::from(op.clone());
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
