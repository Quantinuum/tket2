/// Cost heuristic used to score and select TQE candidates.
///
/// The default uses exponential set weights with a discount of 0.588,
/// a depth weight of 0.3 and a selection limit of five candidates.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CostHeuristic {
    /// Exponentially discounts later commuting sets and compares leading
    /// candidates using normalized weighted cost and projected depth.
    ExponentialWeightedSum {
        /// Discount applied to each successive commuting set, in `[0, 1]`.
        set_discount: f64,
        /// Relative weight of projected depth. Must be finite and nonnegative.
        depth_weight: f64,
        /// Maximum number of cheapest valid candidates compared. Must be positive.
        max_selection_candidates: usize,
    },
}

impl Default for CostHeuristic {
    fn default() -> Self {
        Self::ExponentialWeightedSum {
            set_discount: 0.588,
            depth_weight: 0.3,
            max_selection_candidates: 5,
        }
    }
}
