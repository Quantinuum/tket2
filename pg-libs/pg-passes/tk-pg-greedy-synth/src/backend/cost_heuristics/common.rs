//! Shared calculations used by candidate selection policies.

use crate::backend::CostKernel;
use crate::packed_pg_slice::{PackedOpMeta, PackedPGSlice, SliceIndex};
use crate::tqe::TQE;
use tk_pg_bitpacked::u8_tqe_to_u64;
use tk_pg_qm_tableau::Tableau;

/// Marks the packed positions that contribute to unweighted costs.
pub(super) fn rebuild_unweighted_mask(slice: &PackedPGSlice, mask: &mut Vec<u64>) -> bool {
    assert!(!slice.is_empty(), "cannot build weights for empty slice");

    mask.clear();
    let mut has_pair_ops = false;
    for set in slice.op_sets() {
        for (_, view) in set {
            match view.meta {
                PackedOpMeta::Rotation(_) | PackedOpMeta::Measure(_) => {}
                PackedOpMeta::Reset(_) => has_pair_ops = true,
                PackedOpMeta::ConditionalBox(_) | PackedOpMeta::BlackBox(_) => continue,
            }
            let position = view.bit_range.0;
            if position.chunk >= mask.len() {
                mask.resize(position.chunk + 1, 0);
            }
            mask[position.chunk] |= 1 << position.bit;
        }
    }
    has_pair_ops
}

pub(super) fn unweighted_counts(mask: &[u64], increases: &[u64], decreases: &[u64]) -> (i64, i64) {
    increases.iter().zip(decreases).zip(mask).fold(
        (0, 0),
        |(total_increases, total_decreases), ((increase, decrease), mask)| {
            (
                total_increases + (increase & mask).count_ones() as i64,
                total_decreases + (decrease & mask).count_ones() as i64,
            )
        },
    )
}

pub(super) fn clip_last_words(increases: &mut [u64], decreases: &mut [u64], last_chunk_mask: u64) {
    let last_increase = increases
        .last_mut()
        .expect("packed cost mask must contain at least one word");
    let last_decrease = decreases
        .last_mut()
        .expect("packed cost mask must contain at least one word");
    *last_increase &= last_chunk_mask;
    *last_decrease &= last_chunk_mask;
}

pub(super) fn cost_tableau(slice: &PackedPGSlice, stop: SliceIndex) -> &Tableau {
    if stop.is_end() {
        slice.trailing_tableau()
    } else {
        let PackedOpMeta::BlackBox(black_box) = slice.op(stop) else {
            panic!("cost stop does not identify a black box")
        };
        black_box.tableau()
    }
}

pub(super) fn tableau_counts(kernel: &impl CostKernel, tableau: &Tableau, tqe: TQE) -> (i64, i64) {
    let (gate_z_q0, gate_x_q0, gate_z_q1, gate_x_q1) = u8_tqe_to_u64(tqe.gate_type);
    kernel.unweighted_pair_counts(
        &tableau.qubit_slices_z_bits()[tqe.q0],
        &tableau.qubit_slices_x_bits()[tqe.q0],
        &tableau.qubit_slices_z_bits()[tqe.q1],
        &tableau.qubit_slices_x_bits()[tqe.q1],
        gate_z_q0,
        gate_x_q0,
        gate_z_q1,
        gate_x_q1,
    )
}
