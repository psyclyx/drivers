//! Decoding of words other processors wrote.
use crate::{
    boot::Span,
    download::{Dump, Target},
    remote::partition,
};
use core::num::NonZeroU32;

/// An accepted partition is not empty and below 4 GiB.
#[kani::proof]
fn partitions() {
    let w: u32 = kani::any();
    if let Some(r) = partition(w) {
        assert!(r.base != 0 && r.size != 0);
        assert!(r.base + r.size <= 1 << 32);
        assert_eq!((r.base | r.size) & 0xffff, 0);
        assert_eq!((r.base >> 16 | r.size) as u32, w);
    }
}
/// Known values survive a round trip, others are refused.
#[kani::proof]
fn words() {
    let w: u32 = kani::any();
    assert!(Target::parse(w).is_none_or(|t| t as u32 == w));
    assert_eq!(Target::parse(w).is_some(), w == 0 || w == 2);
    assert!(Dump::parse(w).is_none_or(|d| d as u32 == w));
    assert_eq!(Dump::parse(w).is_some(), w & !0x30 == 0);
}
/// Times do not overflow, whatever the stamps are.
#[kani::proof]
fn times() {
    let s = Span {
        start: kani::any(),
        end: kani::any(),
    };
    let hz = NonZeroU32::new(32_000).unwrap();
    assert!(s.micros(hz) <= u64::from(u32::MAX) * 32);
}
