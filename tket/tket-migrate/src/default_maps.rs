use std::sync::Arc;

use hugr::Extension;
use hugr::builder::{DFGBuilder, Dataflow, DataflowHugr};
use hugr::extension::Version;
use hugr::extension::prelude::{bool_t, qb_t};
use hugr::ops::constant::CustomSerialized;
use hugr::ops::{
    Value,
    constant::{CustomConst, ValueName, downcast_equal_consts},
};
use hugr::types::{ConstTypeError, CustomCheckFailure, Signature, Transformable, Type};

use crate::extension_loading::{get_extension, get_extension_op_by_name};
use crate::migration::Migration;
use crate::update_maps::{
    ConstMapping, OpMapping, OpReplacementTemplate, SimpleTemplate, TypeMapping,
    TypeReplacementTemplate,
};
use tket::passes::replace_types::NodeTemplate;

impl Default for Migration {
    /// Returns a migration with the default set of operation, type, and constant mappings.
    ///
    /// This includes migrations for the Hugr standard library and `tket.*` extensions.
    fn default() -> Self {
        let mut migration = Migration::new_empty();
        migration.add_op_mapping(get_tket_quantum_op_map());
        migration.add_op_mapping(get_bool_op_map());
        add_compute_mappings(
            &mut migration,
            "tket.gpu",
            Version::new(0, 1, 1),
            Version::new(0, 2, 0),
        );
        add_compute_mappings(
            &mut migration,
            "tket.wasm",
            Version::new(0, 4, 1),
            Version::new(0, 5, 0),
        );
        migration.add_type_mapping(get_bool_type_map());
        migration.add_const_mapping(get_bool_const_map());
        migration
    }
}

/// Upgrades compute operations and handle types, preserving their migrated arguments.
fn add_compute_mappings(
    migration: &mut Migration,
    name: &str,
    old_version: Version,
    new_version: Version,
) {
    let old_extension = get_extension(name, &old_version).unwrap();
    let new_extension = get_extension(name, &new_version).unwrap();
    let mut mapping = OpMapping::new(name.into(), old_version.clone());
    for (name, _) in old_extension.operations() {
        mapping.insert(
            name.as_str(),
            OpReplacementTemplate::Parametrized(Arc::new(move |args, _rt| {
                let op = new_extension.instantiate_extension_op(name, args)?;
                Ok(Some(NodeTemplate::SingleOp(op.into())))
            })),
        );
    }
    migration.add_op_mapping(mapping);

    let mut types = TypeMapping::new(name.into(), old_version.clone());
    for (type_name, _) in old_extension.types() {
        let target = new_extension.get_type(type_name).unwrap();
        types.insert(
            type_name.as_str(),
            TypeReplacementTemplate::Parametrized(Arc::new(move |args| {
                Some(
                    target
                        .instantiate(args.to_vec())
                        .expect("Both compute versions accept the same handle type arguments")
                        .into(),
                )
            })),
        );
    }
    migration.add_type_mapping(types);

    // LoadConstant takes its type from the type mapping. Its source constant
    // must acquire the same type while retaining the module's serialized payload.
    let mut constants = ConstMapping::new(name.into(), old_version);
    constants.insert("module", |value, replacer| {
        let module = CustomSerialized::try_from_dyn_custom_const(value.value()).map_err(|e| {
            ConstTypeError::CustomCheckFail(CustomCheckFailure::Message(e.to_string()))
        })?;
        let mut ty = module.get_type();
        ty.transform(replacer)?;
        Ok(CustomSerialized::new(ty, module.value().clone()).into())
    });
    migration.add_const_mapping(constants);
}

/// Maps each `tket.quantum@0.2.1` operation to its namesake in `tket.quantum@0.3.0`.
///
/// `tket.quantum@0.2.1::MeasureFree` is replaced with `tket.quantum@0.3.0::MeasureFree`
/// followed by `tket.measurement@0.1.0::Read` to produce a HUGR boolean.
/// The replacement for `symbolic_angle` preserves the expression argument.
fn get_tket_quantum_op_map() -> OpMapping {
    let extension_name = "tket.quantum";
    let old_quantum_version = Version::new(0, 2, 1);
    let new_quantum_version = Version::new(0, 3, 0);

    let old_quantum_extension = get_extension(extension_name, &old_quantum_version).unwrap();
    let new_quantum_extension = get_extension(extension_name, &new_quantum_version).unwrap();

    let mut mapping = OpMapping::new(extension_name.into(), old_quantum_version);
    mapping.insert_all(
        old_quantum_extension
            .operations()
            .map(|(name, _definition)| {
                let replacement = match name.as_str() {
                    "MeasureFree" => build_measurement_replacement(new_quantum_extension),
                    "symbolic_angle" => {
                        OpReplacementTemplate::Parametrized(Arc::new(move |args, _rt| {
                            let angle =
                                new_quantum_extension.instantiate_extension_op(name, args)?;
                            Ok(Some(NodeTemplate::SingleOp(angle.into())))
                        }))
                    }
                    _ => OpReplacementTemplate::Simple(SimpleTemplate::TemplateInstance(
                        NodeTemplate::SingleOp(
                            get_extension_op_by_name(name, new_quantum_extension)
                                .unwrap()
                                .into(),
                        ),
                    )),
                };
                (name.as_str(), replacement)
            })
            .collect(),
    );
    mapping
}

/// Builds the replacement for MeasureFree.
///
/// The replacement is a linked HUGR with MeasureFree followed by Read.
fn build_measurement_replacement(quantum_extension: &Extension) -> OpReplacementTemplate {
    let measure_free = get_extension_op_by_name("MeasureFree", quantum_extension).unwrap();

    let meas_extension = get_extension("tket.measurement", &Version::new(0, 1, 0)).unwrap();
    let read = get_extension_op_by_name("Read", meas_extension).unwrap();

    // here
    let mut builder = DFGBuilder::new(Signature::new([qb_t()], [bool_t()])).unwrap();
    let [qubit] = builder.input_wires_arr();
    let measurement = builder
        // same as get_instantiated_op
        .add_dataflow_op(measure_free, [qubit])
        .unwrap()
        .out_wire(0);
    let result = builder
        .add_dataflow_op(read, [measurement])
        .unwrap()
        .out_wire(0);
    let replacement = builder.finish_hugr_with_outputs([result]).unwrap();

    OpReplacementTemplate::Simple(SimpleTemplate::TemplateInstance(NodeTemplate::linked_hugr(
        replacement,
    )))
}

/// Define the operation mapping for the `tket.bool@0.2.0` extension.
///
/// - `tket.bool@0.2.0` operations `and`, `eq`, `not`, `or`, and `xor` become
///   the corresponding operations in `logic@0.1.0`.
/// - `tket.bool@0.2.0::read` and `tket.bool@0.2.0::make_opaque` become
///   passthroughs, connecting their inputs directly to their outputs.
fn get_bool_op_map() -> OpMapping {
    let bool_id = "tket.bool";
    let old_version = Version::new(0, 2, 0);
    let mut mapping = OpMapping::new(bool_id.into(), old_version);
    let logic_ext = get_extension("logic", &Version::new(0, 1, 0)).unwrap();
    mapping.insert_all(
        [
            ("and", "And"),
            ("eq", "Eq"),
            ("not", "Not"),
            ("or", "Or"),
            ("xor", "Xor"),
        ]
        .into_iter()
        .map(|(name, replacement)| {
            let op = get_extension_op_by_name(replacement, logic_ext)
                .unwrap()
                .into();
            (
                name,
                OpReplacementTemplate::Simple(SimpleTemplate::TemplateInstance(
                    NodeTemplate::SingleOp(op),
                )),
            )
        })
        .collect(),
    );
    mapping.insert(
        "make_opaque",
        OpReplacementTemplate::Simple(SimpleTemplate::Empty),
    );
    mapping.insert("read", OpReplacementTemplate::Simple(SimpleTemplate::Empty));
    mapping
}

/// Define the mapping to replace the legacy TKET boolean type with the built-in HUGR boolean type.
///
/// Maps `tket.bool@0.2.0::bool` to the type returned by [`bool_t`].
fn get_bool_type_map() -> TypeMapping {
    let mut mapping = TypeMapping::new("tket.bool".into(), Version::new(0, 2, 0));
    mapping.insert("bool", TypeReplacementTemplate::Simple(bool_t()));
    mapping
}

/// The boolean literal defined by `tket.bool@0.2.0`.
/// See the [original implementation](https://github.com/Quantinuum/tket2/blob/b7cda585fd4163af7109e54a36c97a852b693e78/tket/src/extension/bool.rs#L69-L98).
#[derive(Clone, Debug, Hash, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct ConstBool(pub(crate) bool);

#[typetag::serde]
impl CustomConst for ConstBool {
    fn name(&self) -> ValueName {
        format!("ConstBool({})", self.0).into()
    }

    fn get_type(&self) -> Type {
        get_extension("tket.bool", &Version::new(0, 2, 0))
            .unwrap()
            .get_type("bool")
            .unwrap()
            .instantiate([])
            .unwrap()
            .into()
    }

    fn equal_consts(&self, other: &dyn CustomConst) -> bool {
        downcast_equal_consts(self, other)
    }
}

/// Maps legacy [`ConstBool`] literals to HUGR boolean constants with the same value.
fn get_bool_const_map() -> ConstMapping {
    let mut mapping = ConstMapping::new("tket.bool".into(), Version::new(0, 2, 0));
    mapping.insert("bool", |value, _| {
        let b = if let Some(b) = value.value().downcast_ref::<ConstBool>() {
            b.clone()
        } else if let Some(b) = value.value().downcast_ref::<CustomSerialized>() {
            b.clone()
                .try_into_custom_const::<ConstBool>()
                .unwrap_or_else(|_| panic!("bad CustomSerialized bool: {b:?}"))
        } else {
            panic!("Unsupported bool constant {value:?}")
        };

        // let b = value.value().downcast_ref::<ConstBool>().unwrap();
        Ok(Value::from_bool(b.0))
    });
    mapping
}
