//! Heuristics for scoring and selecting TQE candidates.

mod common;
mod lexicographic;
mod weighted;

pub(crate) use lexicographic::LexicographicCosting;
pub(crate) use weighted::WeightedCosting;
