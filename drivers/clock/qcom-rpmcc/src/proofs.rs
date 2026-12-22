use crate::{Clock, Output};
use clock::Demand;
#[kani::proof]
fn bindings() {
    let id: u16 = kani::any();
    if let Ok(out) = Output::decode(id) {
        assert_eq!(out.id(), Some(id));
        assert_eq!(out.active_only, id & 1 != 0);
    }
}
/// One consumer's rate is voted in kHz, rounded up, on its own side and on
/// the active one.
#[kani::proof]
#[kani::stub(u64::div_ceil, div_ceil)]
fn rates_round_up() {
    let hz = u64::from(kani::any::<u32>());
    kani::assume(hz > 0);
    let rounded = |khz: u32| {
        let up = u64::from(khz) * 1000;
        up >= hz && up - hz < 1000
    };
    let out = Clock::Snoc.votes(Demand::Rate(hz), Demand::Off).unwrap();
    assert!(rounded(out.sleep) && out.active == out.sleep);
    let out = Clock::Snoc.votes(Demand::Off, Demand::Rate(hz)).unwrap();
    assert!(rounded(out.active) && out.sleep == 0);
}

/// Of two consumers the faster one decides while the CPUs run, and the
/// normal one alone while they sleep. Rounding is left out here: it is
/// proved above, and never puts a lower rate over a higher one.
#[kani::proof]
#[kani::stub(u64::div_ceil, unrounded)]
fn rates() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    kani::assume(a > 0 && b > 0);
    let out = Clock::Snoc
        .votes(Demand::Rate(u64::from(a)), Demand::Rate(u64::from(b)))
        .unwrap();
    assert_eq!((out.active, out.sleep), (a.max(b), a));
}

fn unrounded(n: u64, d: u64) -> u64 {
    assert_eq!(d, 1000);
    n
}

/// `u64::div_ceil` by its definition: the one multiple of `d` in `n..n + d`,
/// divided. Solvers are slow at finding a quotient and quick at checking one.
fn div_ceil(n: u64, d: u64) -> u64 {
    assert!(d != 0 && n <= u64::MAX - d);
    let q: u64 = kani::any();
    let multiple = q.checked_mul(d);
    kani::assume(multiple.is_some_and(|m| m >= n && m - n < d));
    q
}
