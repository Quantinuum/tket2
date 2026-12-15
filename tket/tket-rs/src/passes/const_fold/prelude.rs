use hugr::extension::{ConstFold, ConstFoldResult, const_fold::fold_out_row};
use hugr::extension::prelude::{NoopDef,TupleOpDef};
use hugr::IncomingPort;
use hugr::types::TypeArg;
use hugr::ops::Value;
use hugr::utils::sorted_consts;

impl ConstFold for TupleOpDef {
    fn fold(
        &self,
        _type_args: &[TypeArg],
        consts: &[(IncomingPort, Value)],
    ) -> ConstFoldResult {
        match self {
            TupleOpDef::MakeTuple => {
                fold_out_row([Value::tuple(sorted_consts(consts).into_iter().cloned())])
            }
            TupleOpDef::UnpackTuple => {
                let c = &consts.first()?.1;
                let Some(vs) = c.as_tuple() else {
                    panic!("This op always takes a Tuple input.");
                };
                fold_out_row(vs.iter().cloned())
            }
        }
    }
}

impl ConstFold for NoopDef {
    fn fold(
        &self,
        _type_args: &[TypeArg],
        consts: &[(IncomingPort, Value)],
    ) -> ConstFoldResult {
        fold_out_row([consts.first()?.1.clone()])
    }
}

impl ConstFold for LoadNatDef {
    fn fold(
        &self,
        type_args: &[TypeArg],
        _consts: &[(IncomingPort, Value)],
    ) -> ConstFoldResult {
        let [arg] = type_args else {
            return None;
        };
        let nat = arg.as_nat();
        if let Some(n) = nat {
            let n_const = ConstUsize::new(n);
            Some(vec![(0.into(), n_const.into())])
        } else {
            None
        }
    }
}

#[cfg(test)]
mod test {
    use hugr::extension::prelude::{ConstUsize,generic::LoadNat};
    use hugr::{types::Term, OutgoingPort};
    use hugr::ops::{Value, OpType};

    #[test]
    fn test_load_nat_fold() {
        let arg = Term::from(5u64);
        let op = LoadNat::new(arg);

        let optype: OpType = op.into();

        if let OpType::ExtensionOp(ext_op) = optype {
            let result = ext_op.constant_fold(&[]);
            let exp_port: OutgoingPort = 0.into();
            let exp_val: Value = ConstUsize::new(5).into();
            assert_eq!(result, Some(vec![(exp_port, exp_val)]));
        } else {
            panic!()
        }
    }

}
