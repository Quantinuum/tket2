//! Packed conjugation and candidate cost backends.
//!
//! `PackedBackend` provides scalar and SIMD implementations for tableau and
//! packed bit operations.
//! `CostKernel` handles the intermediate cost calculations.
//! `WeightedSumStrategy` combines the cost changes into the final TQE cost
//! using a weighted sum.
//! `CostHeuristic` scores candidates and owns the final selection policy.
//!
//! The backend data flow is:
//!
//! ```text
//! Reducer
//! ├── PackedBackend
//! │   └── applies the selected TQE
//! │
//! └── CostHeuristic
//!     └── WeightedCosting<K, W>
//!         ├── CostKernel K
//!         │   └── produces increase and decrease masks
//!         └── WeightedSumStrategy W
//!             └── computes the final TQE cost
//! ```

mod cost_heuristics;
mod cost_kernels;
mod packed_backends;
#[cfg(feature = "unstable_simd")]
mod simd_utils;
mod weighted_sum;

pub(crate) use cost_heuristics::{LexicographicCosting, WeightedCosting};
pub(crate) use packed_backends::ScalarBackend;
#[cfg(feature = "unstable_simd")]
pub(crate) use packed_backends::SimdBackend;
#[cfg(feature = "unstable_simd")]
pub(crate) use weighted_sum::ExpandedSimdWeightedSum;
pub(crate) use weighted_sum::GroupedWeightedSum;
pub(crate) use weighted_sum::{ExpandedSparseWeightedSum, WeightedSumStrategy};

use crate::frontier::GateCandidate;
use crate::packed_pg_slice::{PackedPGSlice, SliceIndex};
use crate::tqe::{TQE, TQEType};
use tk_pg_qm_tableau::Tableau;

/// Operations for conjugating packed Pauli data and tableaux.
pub(crate) trait PackedBackend {
    fn apply_tableau_to_pauli(
        &self,
        tableau: &Tableau,
        z_bits: &[u64],
        x_bits: &[u64],
    ) -> (Vec<u64>, Vec<u64>, bool);
    fn invert_tableau(&self, tableau: &Tableau) -> Tableau;
    fn compose_tableau(&self, lhs: &mut Tableau, rhs: &Tableau);
    fn apply_tqe_all(
        &self,
        zb_q0: &mut [u64],
        xb_q0: &mut [u64],
        zb_q1: &mut [u64],
        xb_q1: &mut [u64],
        sign_bits: &mut [u64],
        gate_type: TQEType,
    );
    fn apply_tqe_to_tableau(&self, tableau: &mut Tableau, tqe: TQE) {
        let (zb_q0, zb_q1, xb_q0, xb_q1, sign_bits) =
            tableau.split_qubit_slices_mut(tqe.q0, tqe.q1);
        self.apply_tqe_all(zb_q0, xb_q0, zb_q1, xb_q1, sign_bits, tqe.gate_type);
    }
}

/// Raw operations for computing intermediate costs.
pub(crate) trait CostKernel {
    /// Marks single string columns whose support cost increases or decreases
    /// after a TQE. Each cost can change only by +1, 0, or -1. The four Pauli
    /// indicators `gate_z_q0`, `gate_x_q0`, `gate_z_q1`, and `gate_x_q1`
    /// specify the TQE.
    fn single_cost_masks(
        &self,
        zb_q0: &[u64],
        xb_q0: &[u64],
        zb_q1: &[u64],
        xb_q1: &[u64],
        gate_z_q0: u64,
        gate_x_q0: u64,
        gate_z_q1: u64,
        gate_x_q1: u64,
        mask: &[u64],
        increases: &mut [u64],
        decreases: &mut [u64],
    );

    /// Marks aligned pairs of columns whose reduction cost increases or
    /// decreases after a TQE. Each cost can change only by +1, 0, or -1. The
    /// four Pauli indicators `gate_z_q0`, `gate_x_q0`, `gate_z_q1`, and
    /// `gate_x_q1` specify the TQE.
    fn pair_cost_masks(
        &self,
        zb_q0: &[u64],
        xb_q0: &[u64],
        zb_q1: &[u64],
        xb_q1: &[u64],
        gate_z_q0: u64,
        gate_x_q0: u64,
        gate_z_q1: u64,
        gate_x_q1: u64,
        mask: &[u64],
        increases: &mut [u64],
        decreases: &mut [u64],
    );

    /// Counts paired strings whose unweighted cost increases or decreases,
    /// returning `(increases, decreases)`.
    fn unweighted_pair_counts(
        &self,
        zb_q0: &[u64],
        xb_q0: &[u64],
        zb_q1: &[u64],
        xb_q1: &[u64],
        gate_z_q0: u64,
        gate_x_q0: u64,
        gate_z_q1: u64,
        gate_x_q1: u64,
    ) -> (i64, i64);

    /// Computes the signed unweighted cost change for paired strings.
    fn unweighted_pair_cost(
        &self,
        zb_q0: &[u64],
        xb_q0: &[u64],
        zb_q1: &[u64],
        xb_q1: &[u64],
        gate_z_q0: u64,
        gate_x_q0: u64,
        gate_z_q1: u64,
        gate_x_q1: u64,
    ) -> i64 {
        let (increases, decreases) = self.unweighted_pair_counts(
            zb_q0, xb_q0, zb_q1, xb_q1, gate_z_q0, gate_x_q0, gate_z_q1, gate_x_q1,
        );
        increases - decreases
    }
}

/// Scores TQE candidates and owns the final selection policy.
pub(crate) trait CostHeuristic {
    /// Candidate cost representation.
    type Cost: Clone + PartialOrd + Send + Sync + 'static;

    /// Updates the heuristic state for the given packed slice.
    fn update(&mut self, slice: &PackedPGSlice);

    /// Computes the TQE cost for the part of `slice` up to `stop`.
    fn tqe_cost(&self, slice: &PackedPGSlice, tqe: TQE, stop: SliceIndex) -> Self::Cost;

    /// Computes the TQE cost for the given tableau.
    fn tqe_tableau_cost(&self, tableau: &Tableau, tqe: TQE) -> Self::Cost;

    /// Chooses a candidate from the ordered valid candidates using current depths.
    fn select_candidate(
        &self,
        candidates: impl Iterator<Item = GateCandidate<Self::Cost>>,
        qubit_depth: &[u64],
    ) -> GateCandidate<Self::Cost>;
}
