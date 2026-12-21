//! Pin the timing clock, skew and register widths at every line rate.
use crate::{Profile, Settle, Timing, wire::Bias};
use csi2::Phy;

fn table() -> Settle {
    match kani::any::<u8>() {
        0 => Settle::Lpe4,
        1 => Settle::Lpe5,
        _ => Settle::Lpp5,
    }
}

#[kani::proof]
fn table_counts_in_range() {
    let r: u16 = kani::any();
    let s = table();
    let count = s.cycles(Phy::Dphy, r);
    assert_eq!(count.is_ok(), (80..=6500).contains(&r));
    if let Ok(n) = count {
        if r <= 1490 {
            assert!((5..=74).contains(&n));
        } else {
            assert!((7..=38).contains(&n));
        }
    }
}

#[kani::proof]
fn trio_clock_and_training() {
    let r: u16 = kani::any();
    let s = table();
    let result = Timing::new(Profile::Dc80, Phy::Cphy, r, s);
    let max = if s == Settle::Lpe4 { 6000 } else { 4500 };
    assert_eq!(result.is_ok(), (80..=max).contains(&r));
    if let Ok(t) = result {
        assert_eq!(t.slow, r < 500);
        assert!(!t.deskew);
        assert_eq!(t.delay, 0);
        assert!((1..=8).contains(&t.cycles));
    }
}

#[kani::proof]
fn differential_timing_word() {
    let r: u16 = kani::any();
    let n: u8 = kani::any();
    let step: u8 = kani::any();
    let result = Timing::new(
        Profile::D52 {
            stepping: step,
            combo: kani::any(),
        },
        Phy::Dphy,
        r,
        Settle::Cycles(n),
    );
    assert_eq!(result.is_ok(), r != 0 && step <= 3);
    if let Ok(t) = result {
        assert_eq!(t.word(), u32::from(n) | (u32::from(r < 1500) << 8));
        assert_eq!(t.deskew, r >= 1500);
        assert!(t.divider < 4 && t.delay < 4);
        assert_eq!(t.delay != 0, (1500..4000).contains(&r));
    }
}

#[kani::proof]
fn shared_bias_equivalence() {
    fn pick() -> Bias {
        match kani::any::<u8>() {
            0 => Bias::V54,
            1 => Bias::V54Trio,
            2 => Bias::V80,
            _ => Bias::V80Trio,
        }
    }
    let a = pick();
    let b = pick();
    let c = pick();
    assert!(a.compatible(a));
    assert_eq!(a.compatible(b), b.compatible(a));
    if a.compatible(b) && b.compatible(c) {
        assert!(a.compatible(c));
    }
    if a.compatible(b) && a != b {
        assert!(matches!(a, Bias::V54 | Bias::V54Trio));
    }
}

#[kani::proof]
fn disjoint_three_trio_claim() {
    let count: usize = kani::any();
    kani::assume(count <= 32);
    let active: u32 = kani::any();
    let id: usize = kani::any();
    let peer: Option<usize> = kani::any();
    let claim = crate::ctrl::trio::claim(count, active, id, peer);
    if let Ok(mask) = claim {
        assert!(id < count);
        assert_eq!(mask & active, 0);
        assert_ne!(mask & (1 << id), 0);
        if let Some(other) = peer {
            assert!(other < count && id != other);
            assert_ne!(mask & (1 << other), 0);
            assert_eq!(mask.count_ones(), 2);
        } else {
            assert_eq!(mask.count_ones(), 1);
        }
    }
}
