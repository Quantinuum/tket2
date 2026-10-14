//! Scalar and SIMD implementations of packed operations.

mod scalar;
#[cfg(feature = "unstable_simd")]
mod simd;

pub(crate) use scalar::ScalarBackend;
#[cfg(feature = "unstable_simd")]
pub(crate) use simd::SimdBackend;
