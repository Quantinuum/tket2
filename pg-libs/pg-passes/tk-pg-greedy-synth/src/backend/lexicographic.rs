//! Lexicographic cost implementation of `TQESelectionBackend`.

use super::costing::{
    clip_last_words, cost_tableau, rebuild_unweighted_mask, tableau_counts, unweighted_counts,
};
use super::{CostKernel, TQESelectionBackend};
use crate::frontier::GateCandidate;
use crate::packed_pg_slice::{Packed2QSlice, PackedPGSlice, SliceIndex};
use crate::tqe::TQE;
use tk_pg_bitpacked::u8_tqe_to_u64;
use tk_pg_qm_tableau::Tableau;

/// Selects by unweighted cost reduction, then by the number of operations helped
/// and harmed, without considering depth.
pub(crate) struct LexicographicCostBackend<K> {
    kernel: K,
    unweighted_mask: Vec<u64>,
    has_pair_ops: bool,
}

impl<K: CostKernel> LexicographicCostBackend<K> {
    pub(crate) fn new(kernel: K) -> Self {
        Self {
            kernel,
            unweighted_mask: Vec::new(),
            has_pair_ops: false,
        }
    }

    fn packed_counts(&self, view: Packed2QSlice<'_>, tqe: TQE) -> (i64, i64) {
        let (gate_z_q0, gate_x_q0, gate_z_q1, gate_x_q1) = u8_tqe_to_u64(tqe.gate_type);
        let mut increase_masks = vec![0; view.zb_q0.len()];
        let mut decrease_masks = vec![0; view.zb_q0.len()];
        self.kernel.single_cost_masks(
            view.zb_q0,
            view.xb_q0,
            view.zb_q1,
            view.xb_q1,
            gate_z_q0,
            gate_x_q0,
            gate_z_q1,
            gate_x_q1,
            view.single_mask,
            &mut increase_masks,
            &mut decrease_masks,
        );
        clip_last_words(
            &mut increase_masks,
            &mut decrease_masks,
            view.last_chunk_mask,
        );
        let mut counts = unweighted_counts(&self.unweighted_mask, &increase_masks, &decrease_masks);
        if self.has_pair_ops {
            self.kernel.pair_cost_masks(
                view.zb_q0,
                view.xb_q0,
                view.zb_q1,
                view.xb_q1,
                gate_z_q0,
                gate_x_q0,
                gate_z_q1,
                gate_x_q1,
                view.pair_mask,
                &mut increase_masks,
                &mut decrease_masks,
            );
            clip_last_words(
                &mut increase_masks,
                &mut decrease_masks,
                view.last_chunk_mask,
            );
            let pair_counts =
                unweighted_counts(&self.unweighted_mask, &increase_masks, &decrease_masks);
            counts.0 += pair_counts.0;
            counts.1 += pair_counts.1;
        }
        counts
    }
}

impl<K: CostKernel> TQESelectionBackend for LexicographicCostBackend<K> {
    type Cost = (i64, i64, i64);

    fn update(&mut self, slice: &PackedPGSlice) {
        self.has_pair_ops = rebuild_unweighted_mask(slice, &mut self.unweighted_mask);
    }

    fn tqe_cost(&self, slice: &PackedPGSlice, tqe: TQE, stop: SliceIndex) -> Self::Cost {
        let (mut increases, mut decreases) =
            self.packed_counts(slice.split_ref(tqe.q0, tqe.q1, stop), tqe);
        let counts = tableau_counts(&self.kernel, cost_tableau(slice, stop), tqe);
        increases += counts.0;
        decreases += counts.1;
        (increases - decreases, -decreases, increases)
    }

    fn tqe_tableau_cost(&self, tableau: &Tableau, tqe: TQE) -> Self::Cost {
        let (increases, decreases) = tableau_counts(&self.kernel, tableau, tqe);
        (increases - decreases, -decreases, increases)
    }

    fn select_candidate(
        &self,
        mut candidates: impl Iterator<Item = GateCandidate<Self::Cost>>,
        _qubit_depth: &[u64],
    ) -> GateCandidate<Self::Cost> {
        candidates.next().expect("no valid candidates found")
    }
}

#[cfg(test)]
#[test]
fn lexicographic_cost_and_selection() {
    use super::ScalarBackend;
    use crate::frontier::Frontier;
    use rand::{SeedableRng, rngs::StdRng};
    use tk_pg_bitpacked::{XX_U8, ZZ_U8};
    use tk_pg_core::{Op, Pauli, RotationData};

    let mut slice = PackedPGSlice::new(3);
    for paulis in [
        vec![Pauli::X, Pauli::Y, Pauli::I],
        vec![Pauli::Z, Pauli::I, Pauli::Z],
        vec![Pauli::X, Pauli::Z, Pauli::I],
    ] {
        slice.push_op(
            &Op::Rotation {
                data: RotationData::new(paulis, 0.25),
            },
            &ScalarBackend,
        );
    }
    let mut backend = LexicographicCostBackend::new(ScalarBackend);
    backend.update(&slice);
    let mut frontier = Frontier::new(3);
    frontier.rebuild(&slice);
    let mut rng = StdRng::seed_from_u64(0x5EED);
    let gates = frontier.sample_gates(100, &mut rng);
    // Both candidates reduce net cost by one across rotations. XX helps two
    // rotations and harms one; ZZ helps one and harms none. The identity
    // tableau adds two increases to each candidate.
    for (gate_type, expected_cost) in [(ZZ_U8, (1, -1, 2)), (XX_U8, (1, -2, 3))] {
        let gate = gates
            .iter()
            .find(|gate| {
                gate.tqe
                    == TQE {
                        gate_type,
                        q0: 0,
                        q1: 1,
                    }
            })
            .unwrap();
        assert_eq!(
            backend.tqe_tableau_cost(&Tableau::eye(3), gate.tqe),
            (2, 0, 2)
        );
        let stop = slice.stop_point(gate.tqe);
        let cost = backend.tqe_cost(&slice, gate.tqe, stop);
        assert_eq!(cost, expected_cost);
        frontier.insert_candidate(*gate, cost, Some(stop));
    }
    let candidates = frontier.candidates().enumerate().map(|(index, candidate)| {
        assert_eq!(index, 0, "selection must only request the first candidate");
        candidate
    });
    let selected = backend.select_candidate(candidates, &[]);
    assert_eq!(selected.gate.tqe.gate_type, XX_U8);
}
