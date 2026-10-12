//! Concurrent storage and lazy invalidation of sampled TQE candidates.

use super::{FrontierIndex, FrontierReductionGate};
use crate::packed_pg_slice::SliceIndex;
use crate::tqe::TQE;
use crossbeam_skiplist::{SkipSet, set};
use std::cmp::Ordering;

#[derive(Debug, Clone)]
pub(crate) struct GateCandidate {
    pub(crate) gate: FrontierReductionGate,
    q0_version: usize,
    q1_version: usize,
    pub(crate) cost: f64,
    pub(crate) stop: Option<SliceIndex>,
}

impl PartialEq for GateCandidate {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for GateCandidate {}

impl PartialOrd for GateCandidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for GateCandidate {
    /// Orders by cost, then by the complete candidate identity.
    ///
    /// The identity includes the TQE, frontier witness, qubit versions and stop
    /// point. Exact repeated samples collapse in the skip set, while refreshed
    /// candidates and separate witnesses remain distinct until stale entries
    /// are removed lazily.
    fn cmp(&self, other: &Self) -> Ordering {
        self.cost
            .partial_cmp(&other.cost)
            .expect("candidate costs must be finite")
            .then_with(|| self.gate.tqe.q0.cmp(&other.gate.tqe.q0))
            .then_with(|| self.gate.tqe.q1.cmp(&other.gate.tqe.q1))
            .then_with(|| self.gate.tqe.gate_type.cmp(&other.gate.tqe.gate_type))
            .then_with(|| self.gate.frontier_index.cmp(&other.gate.frontier_index))
            .then_with(|| self.q0_version.cmp(&other.q0_version))
            .then_with(|| self.q1_version.cmp(&other.q1_version))
            .then_with(|| self.stop.cmp(&other.stop))
    }
}

pub(super) struct GatePool {
    candidates: SkipSet<GateCandidate>,
    qubit_versions: Vec<usize>,
}

/// Keeps stale handles alive until scanning finishes, then deletes them.
pub(super) struct CandidateIter<'a, F> {
    pool: &'a GatePool,
    eligible: F,
    entries: set::Iter<'a, GateCandidate>,
    stale: Vec<set::Entry<'a, GateCandidate>>,
}

impl<F: Fn(FrontierIndex) -> bool> Iterator for CandidateIter<'_, F> {
    type Item = GateCandidate;

    fn next(&mut self) -> Option<Self::Item> {
        for entry in self.entries.by_ref() {
            let candidate = entry.value();
            if self.pool.is_current(candidate) && (self.eligible)(candidate.gate.frontier_index) {
                return Some(candidate.clone());
            }
            self.stale.push(entry);
        }
        None
    }
}

impl<F> Drop for CandidateIter<'_, F> {
    fn drop(&mut self) {
        for entry in &self.stale {
            entry.remove();
        }
    }
}

impl GatePool {
    pub(super) fn new(n_qubits: usize) -> Self {
        Self {
            candidates: SkipSet::new(),
            qubit_versions: vec![0; n_qubits],
        }
    }

    pub(super) fn clear(&mut self) {
        self.candidates.clear();
        self.qubit_versions.fill(0);
    }

    /// Inserts a scored candidate into the concurrent skip set.
    pub(super) fn insert(&self, gate: FrontierReductionGate, cost: f64, stop: Option<SliceIndex>) {
        assert!(cost.is_finite(), "candidate costs must be finite");
        let tqe = gate.tqe;
        self.candidates.insert(GateCandidate {
            gate,
            q0_version: self.qubit_versions[tqe.q0],
            q1_version: self.qubit_versions[tqe.q1],
            cost,
            stop,
        });
    }

    /// Invalidates every candidate touching the selected TQE qubits by
    /// advancing the version for each qubit without scanning the pool.
    pub(super) fn invalidate(&mut self, tqe: TQE) {
        self.qubit_versions[tqe.q0] += 1;
        self.qubit_versions[tqe.q1] += 1;
    }

    /// Scans in cost order and deletes visited invalid entries when dropped.
    pub(super) fn candidates(
        &self,
        eligible: impl Fn(FrontierIndex) -> bool,
    ) -> CandidateIter<'_, impl Fn(FrontierIndex) -> bool> {
        CandidateIter {
            pool: self,
            eligible,
            entries: self.candidates.iter(),
            stale: Vec::new(),
        }
    }

    pub(super) fn remove(&self, candidate: &GateCandidate) {
        self.candidates.remove(candidate);
    }

    fn is_current(&self, candidate: &GateCandidate) -> bool {
        let tqe = candidate.gate.tqe;
        candidate.q0_version == self.qubit_versions[tqe.q0]
            && candidate.q1_version == self.qubit_versions[tqe.q1]
    }
}

#[cfg(test)]
#[path = "gate_pool/tests.rs"]
mod tests;
