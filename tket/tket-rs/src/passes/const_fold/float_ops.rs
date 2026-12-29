use std::sync::Weak;
use strum::IntoEnumIterator;
use hugr::IncomingPort;
use hugr::extension::{ConstFold, Extension, ConstFoldResult, OpDef, prelude::ConstString, simple_op::MakeExtensionOp};
use hugr::std_extensions::arithmetic::float_ops::{EXTENSION_ID, FloatOps};
use hugr::std_extensions::arithmetic::float_types::ConstF64;
use hugr::{ops::Value, types::TypeArg, utils::sorted_consts};

pub(crate) fn add_impls(ext: &mut Extension, w: &Weak<Extension>) {
    assert_eq!(ext.name(), &EXTENSION_ID);
    for op in FloatOps::iter() {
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

fn set_fold(op: &FloatOps, def: &mut OpDef) {
    use FloatOps::*;

    match op {
        fmax | fmin | fadd | fsub | fmul | fdiv | fpow => {
            def.set_constant_folder(BinaryFold::from_op(op));
        }
        feq | fne | flt | fgt | fle | fge => def.set_constant_folder(CmpFold::from_op(*op)),
        fneg | fabs | ffloor | fceil | fround | froundeven => {
            def.set_constant_folder(UnaryFold::from_op(op))
        }
        ftostring => def.set_constant_folder(ToStringFold::from_op(op)),
        // We could just return here, but we'll fail fast if the extension is updated
        _ => panic!("Unknown float op {op:?}"),
    }
}

/// Extract float values from constants in port order.
fn get_floats<const N: usize>(consts: &[(IncomingPort, Value)]) -> Option<[f64; N]> {
    let consts: [&Value; N] = sorted_consts(consts).try_into().ok()?;

    let mut floats: [f64; N] = [0.0; N];
    for (constant, out) in std::iter::zip(consts, &mut floats) {
        let const_f64 = constant.get_custom_value::<ConstF64>()?;
        *out = const_f64.value();
    }
    Some(floats)
}

/// Fold binary operations
struct BinaryFold(Box<dyn Fn(f64, f64) -> f64 + Send + Sync>);
impl BinaryFold {
    fn from_op(op: &FloatOps) -> Self {
        use FloatOps::*;
        Self(Box::new(match op {
            fmax => f64::max,
            fmin => f64::min,
            fadd => std::ops::Add::add,
            fsub => std::ops::Sub::sub,
            fmul => std::ops::Mul::mul,
            fdiv => std::ops::Div::div,
            fpow => f64::powf,
            _ => panic!("not binary op"),
        }))
    }
}
impl ConstFold for BinaryFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [f1, f2] = get_floats(consts)?;
        let x: f64 = (self.0)(f1, f2);
        if !x.is_finite() {
            return None;
        }
        let res = ConstF64::new(x);
        Some(vec![(0.into(), res.into())])
    }
}

/// Fold comparisons.
struct CmpFold(Box<dyn Fn(f64, f64) -> bool + Send + Sync>);
impl CmpFold {
    fn from_op(op: FloatOps) -> Self {
        use FloatOps::*;
        Self(Box::new(move |x, y| {
            (match op {
                feq => f64::eq,
                fne => f64::ne,
                flt => f64::lt,
                fgt => f64::gt,
                fle => f64::le,
                fge => f64::ge,
                _ => panic!("not cmp op"),
            })(&x, &y)
        }))
    }
}

impl ConstFold for CmpFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [f1, f2] = get_floats(consts)?;

        let res = Value::from_bool((self.0)(f1, f2));

        Some(vec![(0.into(), res)])
    }
}

/// Fold unary operations
struct UnaryFold(Box<dyn Fn(f64) -> f64 + Send + Sync>);
impl UnaryFold {
    fn from_op(op: &FloatOps) -> Self {
        use FloatOps::*;
        Self(Box::new(match op {
            fneg => std::ops::Neg::neg,
            fabs => f64::abs,
            ffloor => f64::floor,
            fceil => f64::ceil,
            fround => f64::round,
            froundeven => f64::round_ties_even,
            _ => panic!("not unary op."),
        }))
    }
}

impl ConstFold for UnaryFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [f1] = get_floats(consts)?;
        let x: f64 = (self.0)(f1);
        if !x.is_finite() {
            return None;
        }
        let res = ConstF64::new(x);
        Some(vec![(0.into(), res.into())])
    }
}

/// Fold string-conversion operations
struct ToStringFold(Box<dyn Fn(f64) -> String + Send + Sync>);
impl ToStringFold {
    fn from_op(_op: &FloatOps) -> Self {
        Self(Box::new(|x| x.to_string()))
    }
}
impl ConstFold for ToStringFold {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        let [f] = get_floats(consts)?;
        let res = ConstString::new((self.0)(f));
        Some(vec![(0.into(), res.into())])
    }
}

#[cfg(test)]
mod test {
    use cgmath::AbsDiffEq;
    use hugr::IncomingPort;
    use hugr::extension::simple_op::MakeRegisteredOp;
    use hugr::ops::{OpTrait, OpType, Value, constant::CustomSerialized};
    use hugr::std_extensions::arithmetic::{float_ops::FloatOps, float_types::ConstF64};
    use rstest::rstest;
    use strum::IntoEnumIterator;

    #[rstest]
    #[case::fadd(FloatOps::fadd, &[0.1, 0.2], &[0.30000000000000004])]
    #[case::fsub(FloatOps::fsub, &[1., 2.], &[-1.])]
    #[case::fneg(FloatOps::fneg, &[42.42], &[-42.42])]
    #[case::fmul(FloatOps::fmul, &[2., 3.], &[6.])]
    #[case::fdiv(FloatOps::fdiv, &[7., 2.], &[3.5])]
    #[case::fpow(FloatOps::fpow, &[0.5, 3.], &[0.125])]
    #[case::ffloor(FloatOps::ffloor, &[42.42], &[42.])]
    #[case::fceil(FloatOps::fceil, &[42.42], &[43.])]
    #[case::fround(FloatOps::fround, &[42.42], &[42.])]
    fn float_fold(#[case] op: FloatOps, #[case] inputs: &[f64], #[case] outputs: &[f64]) {
        let consts: Vec<_> = inputs
            .iter()
            .enumerate()
            .map(|(i, &x)| (i.into(), Value::extension(ConstF64::new(x))))
            .collect();

        let res = op
            .to_extension_op()
            .unwrap()
            .constant_fold(&consts)
            .unwrap();

        for (i, expected) in outputs.iter().enumerate() {
            let res_val: f64 = res
                .get(i)
                .unwrap()
                .1
                .get_custom_value::<ConstF64>()
                .expect("This function assumes all incoming constants are floats.")
                .value();

            assert!(
                res_val.abs_diff_eq(expected, f64::EPSILON),
                "expected {expected:?}, got {res_val:?}"
            );
        }
    }

    /// Check that opaque constants don't cause panics when they fail to be folded.
    #[rstest]
    fn float_opaque_fold() {
        for op in FloatOps::iter() {
            let optype = OpType::from(op);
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
            assert_eq!(res, None);
        }
    }
}
