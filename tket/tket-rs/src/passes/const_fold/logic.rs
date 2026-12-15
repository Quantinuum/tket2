use hugr::IncomingPort;
use hugr::extension::{ConstFold, ConstFoldResult};
use hugr::ops::Value;
use hugr::std_extensions::logic::LogicOp;
use hugr::types::TypeArg;
use hugr::utils::sorted_consts;

impl ConstFold for LogicOp {
    fn fold(&self, _type_args: &[TypeArg], consts: &[(IncomingPort, Value)]) -> ConstFoldResult {
        match self {
            Self::And => {
                let inps = read_inputs(consts)?;
                let res = inps.iter().all(|x| *x);
                // We can only fold to true if we have a const for all our inputs.
                (!res || inps.len() as u64 == 2).then_some(vec![(0.into(), Value::from_bool(res))])
            }
            Self::Or => {
                let inps = read_inputs(consts)?;
                let res = inps.iter().any(|x| *x);
                // We can only fold to false if we have a const for all our inputs
                (res || inps.len() as u64 == 2).then_some(vec![(0.into(), Value::from_bool(res))])
            }
            Self::Eq => {
                let inps = read_inputs(consts)?;
                let [lhs, rhs] = inps.as_slice() else {
                    return None;
                };
                Some(vec![(0.into(), Value::from_bool(lhs == rhs))])
            }
            Self::Not => {
                let inps = read_inputs(consts)?;
                let res = inps.iter().all(|x| !*x);
                (!res || inps.len() as u64 == 1).then_some(vec![(0.into(), Value::from_bool(res))])
            }
            Self::Xor => {
                let inps = read_inputs(consts)?;
                let res = inps.iter().fold(false, |acc, x| acc ^ *x);
                (inps.len() as u64 == 2).then_some(vec![(0.into(), Value::from_bool(res))])
            }
        }
    }
}

fn read_inputs(consts: &[(IncomingPort, Value)]) -> Option<Vec<bool>> {
    let true_val = Value::true_val();
    let false_val = Value::false_val();
    let inps: Option<Vec<bool>> = sorted_consts(consts)
        .into_iter()
        .map(|c| {
            if c == &true_val {
                Some(true)
            } else if c == &false_val {
                Some(false)
            } else {
                None
            }
        })
        .collect();
    let inps = inps?;
    Some(inps)
}

#[cfg(test)]
mod test {
    use hugr::extension::ConstFold;
    use hugr::ops::Value;
    use hugr::std_extensions::logic::LogicOp;
    use itertools::Itertools;
    use rstest::rstest;

    #[rstest]
    #[case(LogicOp::And, [true, true], true)]
    #[case(LogicOp::And, [true, false], false)]
    #[case(LogicOp::Or, [false, true], true)]
    #[case(LogicOp::Or, [false, false], false)]
    #[case(LogicOp::Eq, [true, false], false)]
    #[case(LogicOp::Eq, [false, false], true)]
    #[case(LogicOp::Not, [false], true)]
    #[case(LogicOp::Not, [true], false)]
    #[case(LogicOp::Xor, [true, false], true)]
    #[case(LogicOp::Xor, [true, true], false)]
    fn const_fold(
        #[case] op: LogicOp,
        #[case] ins: impl IntoIterator<Item = bool>,
        #[case] out: bool,
    ) {
        let in_vals = ins
            .into_iter()
            .enumerate()
            .map(|(i, b)| (i.into(), Value::from_bool(b)))
            .collect_vec();
        assert_eq!(
            Some(vec![(0.into(), Value::from_bool(out))]),
            op.fold(&[(in_vals.len() as u64).into()], &in_vals)
        );
    }

    #[rstest]
    #[case(LogicOp::And, [Some(true), None], None)]
    #[case(LogicOp::And, [Some(false), None], Some(false))]
    #[case(LogicOp::And, [None, Some(true)], None)]
    #[case(LogicOp::And, [None, Some(false)], Some(false))]
    #[case(LogicOp::Or, [Some(false), None], None)]
    #[case(LogicOp::Or, [Some(true), None], Some(true))]
    #[case(LogicOp::Or, [None, Some(false)], None)]
    #[case(LogicOp::Or, [None, Some(true)], Some(true))]
    #[case(LogicOp::Eq, [None, Some(false)], None)]
    #[case(LogicOp::Eq, [None, Some(true)], None)]
    #[case(LogicOp::Eq, [Some(false), None], None)]
    #[case(LogicOp::Eq, [Some(true), None], None)]
    #[case(LogicOp::Not, [None], None)]
    #[case(LogicOp::Xor, [None, Some(true)], None)]
    #[case(LogicOp::Xor, [None, Some(false)], None)]
    #[case(LogicOp::Xor, [Some(true), None], None)]
    #[case(LogicOp::Xor, [Some(false), None], None)]
    fn partial_const_fold(
        #[case] op: LogicOp,
        #[case] ins: impl IntoIterator<Item = Option<bool>>,
        #[case] mb_out: Option<bool>,
    ) {
        let in_vals0 = ins.into_iter().enumerate().collect_vec();
        let num_args = in_vals0.len() as u64;
        let in_vals = in_vals0
            .into_iter()
            .filter_map(|(i, mb_b)| mb_b.map(|b| (i.into(), Value::from_bool(b))))
            .collect_vec();
        assert_eq!(
            mb_out.map(|out| vec![(0.into(), Value::from_bool(out))]),
            op.fold(&[num_args.into()], &in_vals)
        );
    }
}
