//! Stand-ins for standard functions that solvers find hard, for proofs in
//! any crate: `#[kani::stub(u64::div_ceil, hw::stubs::div_ceil)]`.
//!
//! Each returns any value its documentation allows and no other. A proof
//! that uses one is about our code, given that the function does what it
//! says.

/// `u64::div_ceil`: the one multiple of `d` in `n..n + d`, divided. Solvers
/// are slow at finding a quotient and quick at checking one.
#[must_use]
pub fn div_ceil(n: u64, d: u64) -> u64 {
    assert!(d != 0 && n <= u64::MAX - d);
    let q: u64 = kani::any();
    let multiple = q.checked_mul(d);
    kani::assume(multiple.is_some_and(|m| m >= n && m - n < d));
    q
}
