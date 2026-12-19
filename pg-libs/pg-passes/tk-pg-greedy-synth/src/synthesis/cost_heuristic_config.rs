/// Configuration of the heuristic used to score and select TQE candidates.
///
/// The default uses exponential set weights with a discount of 0.588,
/// a depth weight of 0.3 and a selection limit of five candidates.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CostHeuristicConfig {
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
    /// Ranks candidates by unweighted cost reduction, then by the number of
    /// operations improved and worsened. Circuit depth does not affect selection.
    ///
    /// Uses the integer tuple ranking described in
    /// [Symphony](https://arxiv.org/abs/2608.11579), applied to the current
    /// costing window and its attached or trailing tableau.
    Lexicographic,
}

impl Default for CostHeuristicConfig {
    fn default() -> Self {
        Self::ExponentialWeightedSum {
            set_discount: 0.588,
            depth_weight: 0.3,
            max_selection_candidates: 5,
        }
    }
}
