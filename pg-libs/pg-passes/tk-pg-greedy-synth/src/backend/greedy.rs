//! A greedy heuristic implementation of the `TQESelectionBackend` trait.

use super::{CostKernel, TQESelectionBackend, WeightedSumStrategy};
use crate::frontier::GateCandidate;
use crate::packed_pg_slice::{Packed2QSlice, PackedOpMeta, PackedPGSlice, SliceIndex};
use crate::tqe::TQE;
use std::collections::HashMap;
use tk_pg_bitpacked::u8_tqe_to_u64;
use tk_pg_qm_tableau::Tableau;

/// Stores cost metadata for a slice.
struct GreedyCostMetadata {
    black_box_weights: HashMap<SliceIndex, f64>,
    tableau_weight: f64,
    has_pair_ops: bool,
    unweighted_mask: Vec<u64>,
}

impl GreedyCostMetadata {
    fn new() -> Self {
        Self {
            black_box_weights: HashMap::new(),
            tableau_weight: 0.0,
            has_pair_ops: false,
            unweighted_mask: Vec::new(),
        }
    }

    /// Rebuilds the black box weights and trailing tableau weight for the
    /// current slice.
    ///
    /// Each later commuting set is discounted by `set_discount`.
    fn rebuild(&mut self, slice: &PackedPGSlice, set_discount: f64) {
        assert!(!slice.is_empty(), "cannot build weights for empty slice");

        self.black_box_weights.clear();
        self.has_pair_ops = false;

        let mut current_weight = 1.0;
        for set in slice.op_sets() {
            for (index, view) in set {
                match view.meta {
                    PackedOpMeta::Rotation(_) | PackedOpMeta::Measure(_) => {}
                    PackedOpMeta::Reset(_) => self.has_pair_ops = true,
                    PackedOpMeta::BlackBox(_) => {
                        self.black_box_weights.insert(index, current_weight);
                    }
                    PackedOpMeta::ConditionalBox(_) => {
                        self.has_pair_ops = true;
                    }
                }
            }
            current_weight *= set_discount;
        }

        self.tableau_weight = current_weight;
    }

    /// Marks the packed positions that contribute to unweighted costs.
    fn rebuild_unweighted(&mut self, slice: &PackedPGSlice) {
        assert!(!slice.is_empty(), "cannot build weights for empty slice");

        self.unweighted_mask.clear();
        self.has_pair_ops = false;
        for set in slice.op_sets() {
            for (_, view) in set {
                match view.meta {
                    PackedOpMeta::Rotation(_) | PackedOpMeta::Measure(_) => {}
                    PackedOpMeta::Reset(_) => self.has_pair_ops = true,
                    PackedOpMeta::ConditionalBox(_) | PackedOpMeta::BlackBox(_) => continue,
                }
                let position = view.bit_range.0;
                if position.chunk >= self.unweighted_mask.len() {
                    self.unweighted_mask.resize(position.chunk + 1, 0);
                }
                self.unweighted_mask[position.chunk] |= 1 << position.bit;
            }
        }
    }
}

/// A greedy TQE selection policy balancing weight reduction and circuit depth.
///
/// Scores candidates by weighted reduction, with exponentially decreasing
/// weights across successive commuting sets. Selects among the leading
/// candidates by combining normalized weighted cost and projected depth.
pub(crate) struct WeightedCostBackend<K, W>
where
    K: CostKernel,
    W: WeightedSumStrategy,
{
    kernel: K,
    weighted_sum: W,
    metadata: GreedyCostMetadata,
    set_discount: f64,
    depth_weight: f64,
    max_selection_candidates: usize,
}

impl<K, W> WeightedCostBackend<K, W>
where
    K: CostKernel,
    W: WeightedSumStrategy,
{
    pub(crate) fn new(
        kernel: K,
        weighted_sum: W,
        set_discount: f64,
        depth_weight: f64,
        max_selection_candidates: usize,
    ) -> Self {
        assert!(
            (0.0..=1.0).contains(&set_discount),
            "set discount must be between zero and one"
        );
        assert!(
            depth_weight.is_finite() && depth_weight >= 0.0,
            "depth weight must be finite and nonnegative"
        );
        assert!(
            max_selection_candidates > 0,
            "selection candidate limit must be positive"
        );
        Self {
            kernel,
            weighted_sum,
            metadata: GreedyCostMetadata::new(),
            set_discount,
            depth_weight,
            max_selection_candidates,
        }
    }

    /// Computes weighted support cost changes for single operations and, when
    /// present, aligned pair operations.
    fn packed_cost(
        &self,
        view: Packed2QSlice<'_>,
        gate_z_q0: u64,
        gate_x_q0: u64,
        gate_z_q1: u64,
        gate_x_q1: u64,
    ) -> f64 {
        let mut increases = vec![0; view.zb_q0.len()];
        let mut decreases = vec![0; view.zb_q0.len()];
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
            &mut increases,
            &mut decreases,
        );
        clip_last_words(&mut increases, &mut decreases, view.last_chunk_mask);
        let mut cost = self.cost_delta(&increases, &decreases);
        if self.metadata.has_pair_ops {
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
                &mut increases,
                &mut decreases,
            );
            clip_last_words(&mut increases, &mut decreases, view.last_chunk_mask);
            cost += self.cost_delta(&increases, &decreases);
        }
        cost
    }

    fn cost_delta(&self, increases: &[u64], decreases: &[u64]) -> f64 {
        if self.set_discount == 1.0 {
            increases
                .iter()
                .zip(decreases)
                .zip(&self.metadata.unweighted_mask)
                .map(|((increase, decrease), mask)| {
                    (increase & mask).count_ones() as i64 - (decrease & mask).count_ones() as i64
                })
                .sum::<i64>() as f64
        } else {
            self.weighted_sum.weighted_delta(increases, decreases)
        }
    }
}

fn clip_last_words(increases: &mut [u64], decreases: &mut [u64], last_chunk_mask: u64) {
    let last_increase = increases
        .last_mut()
        .expect("packed cost mask must contain at least one word");
    let last_decrease = decreases
        .last_mut()
        .expect("packed cost mask must contain at least one word");
    *last_increase &= last_chunk_mask;
    *last_decrease &= last_chunk_mask;
}

impl<K, W> TQESelectionBackend for WeightedCostBackend<K, W>
where
    K: CostKernel,
    W: WeightedSumStrategy,
{
    type Cost = f64;

    fn update(&mut self, slice: &PackedPGSlice) {
        if self.set_discount == 1.0 {
            self.metadata.rebuild_unweighted(slice);
        } else {
            self.weighted_sum.prepare(slice, self.set_discount);
            self.metadata.rebuild(slice, self.set_discount);
        }
    }

    fn tqe_cost(&self, slice: &PackedPGSlice, tqe: TQE, stop: SliceIndex) -> Self::Cost {
        let (gate_z_q0, gate_x_q0, gate_z_q1, gate_x_q1) = u8_tqe_to_u64(tqe.gate_type);
        let cost = self.packed_cost(
            slice.split_ref(tqe.q0, tqe.q1, stop),
            gate_z_q0,
            gate_x_q0,
            gate_z_q1,
            gate_x_q1,
        );
        let tableau = if stop.is_end() {
            slice.trailing_tableau()
        } else {
            let PackedOpMeta::BlackBox(black_box) = slice.op(stop) else {
                panic!("cost stop does not identify a black box")
            };
            black_box.tableau()
        };
        let tableau_cost = self.tqe_tableau_cost(tableau, tqe);
        if self.set_discount == 1.0 {
            return cost + tableau_cost;
        }
        let weight = if stop.is_end() {
            self.metadata.tableau_weight
        } else {
            self.metadata.black_box_weights[&stop]
        };
        cost + weight * tableau_cost
    }

    fn tqe_tableau_cost(&self, tableau: &Tableau, tqe: TQE) -> Self::Cost {
        let (gate_z_q0, gate_x_q0, gate_z_q1, gate_x_q1) = u8_tqe_to_u64(tqe.gate_type);
        self.kernel.unweighted_pair_cost(
            &tableau.qubit_slices_z_bits()[tqe.q0],
            &tableau.qubit_slices_x_bits()[tqe.q0],
            &tableau.qubit_slices_z_bits()[tqe.q1],
            &tableau.qubit_slices_x_bits()[tqe.q1],
            gate_z_q0,
            gate_x_q0,
            gate_z_q1,
            gate_x_q1,
        ) as f64
    }

    fn select_candidate(
        &self,
        mut candidates: impl Iterator<Item = GateCandidate<Self::Cost>>,
        qubit_depth: &[u64],
    ) -> GateCandidate<Self::Cost> {
        if self.depth_weight == 0.0 {
            return candidates.next().expect("no valid candidates found");
        }

        // Compare cost and depth across the cheapest candidates.
        let mut shortlist = Vec::with_capacity(self.max_selection_candidates);
        shortlist.extend(candidates.take(self.max_selection_candidates));
        let candidates = shortlist;
        assert!(!candidates.is_empty(), "no valid candidates found");

        let depths: Vec<_> = candidates
            .iter()
            .map(|candidate| {
                let tqe = candidate.gate.tqe;
                qubit_depth[tqe.q0].max(qubit_depth[tqe.q1]) + 1
            })
            .collect();

        // Normalisation based on the minimum and maximum gate costs and depths.
        let mut minimum_depth = u64::MAX;
        let mut maximum_depth = 0;
        let mut minimum_depth_index = 0;
        let mut minimum_gate_cost = f64::INFINITY;
        let mut maximum_gate_cost = f64::NEG_INFINITY;
        let mut minimum_gate_cost_index = 0;

        for (index, candidate) in candidates.iter().enumerate() {
            if candidate.cost < minimum_gate_cost {
                minimum_gate_cost = candidate.cost;
                minimum_gate_cost_index = index;
            }
            maximum_gate_cost = maximum_gate_cost.max(candidate.cost);
        }
        for (index, depth) in depths.iter().copied().enumerate() {
            if depth < minimum_depth {
                minimum_depth = depth;
                minimum_depth_index = index;
            }
            maximum_depth = maximum_depth.max(depth);
        }

        let gate_cost_range = maximum_gate_cost - minimum_gate_cost;
        let depth_range = maximum_depth - minimum_depth;
        let best_index = if gate_cost_range.abs() <= 1e-8 {
            minimum_depth_index
        } else if depth_range == 0 {
            minimum_gate_cost_index
        } else {
            candidates
                .iter()
                .zip(&depths)
                .enumerate()
                // Selection is based on the weighted sum of normalised gate cost and depth.
                .map(|(index, (candidate, depth))| {
                    let normalised_gate = (candidate.cost - minimum_gate_cost) / gate_cost_range;
                    let normalised_depth = (*depth - minimum_depth) as f64 / depth_range as f64;
                    (
                        index,
                        normalised_gate + self.depth_weight * normalised_depth,
                    )
                })
                .min_by(|(_, left), (_, right)| left.partial_cmp(right).unwrap())
                .unwrap()
                .0
        };

        candidates[best_index].clone()
    }
}
