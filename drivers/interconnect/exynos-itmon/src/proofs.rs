//! Selector, timer, address and trace decoding bounds.
use crate::{Detection, Direction, Frozen, Group, Record, Timeout, ctrl::selector};
#[kani::proof]
fn window() {
    let start: u64 = kani::any();
    let end: u64 = kani::any();
    if let Ok([lo, hi, upper]) = (Detection { start, end }).words() {
        assert!(start <= end && end < 1 << 48);
        assert_eq!(u64::from(lo) | (u64::from(upper & 65535) << 32), start);
        assert_eq!(u64::from(hi) | (u64::from(upper >> 16) << 32), end);
    } else {
        assert!(start > end || end >= 1 << 48)
    }
}
#[kani::proof]
fn timer() {
    let ticks: u32 = kani::any();
    let freeze: bool = kani::any();
    if let Ok(word) = (Timeout { ticks, freeze }).word() {
        assert_eq!(word >> 4, ticks);
        assert!(ticks > 0);
        assert_eq!(word & 15, 1 | u32::from(freeze) << 1);
        assert_ne!(word, u32::MAX)
    } else {
        assert!(ticks == 0 || ticks >= 1 << 28)
    }
}
#[kani::proof]
fn point() {
    let n: usize = kani::any();
    let bank: u8 = kani::any();
    let index: u8 = kani::any();
    let direction = if kani::any() {
        Direction::Read
    } else {
        Direction::Write
    };
    if let Some(word) = selector(n, bank, direction, index) {
        assert!(usize::from(bank) < n && bank < 32);
        assert_eq!(word >> 16, u32::from(bank));
        assert_eq!(word & 65535, u32::from(index));
        assert!(index < 128);
        if direction == Direction::Write {
            assert!(index < 64)
        }
    }
}
#[kani::proof]
fn error() {
    let raw: [u32; 7] = kani::any();
    let r = Record {
        group: Group::Nocl0Data,
        raw,
        enabled: kani::any(),
    };
    let t = r.transfer();
    assert_eq!(t.address as u32, raw[2]);
    assert_eq!(t.address >> 32, u64::from(raw[3] & 65535));
    assert!(t.bytes() > 0 && t.bytes() <= 2048);
    assert_eq!(t.user as u32, raw[5]);
    assert_eq!(t.user >> 32, u64::from(raw[6]));
    assert_eq!(r.source_id(), (raw[0] >> 24) as u8);
    assert_eq!(r.detector_id(), ((raw[0] >> 16) & 255) as u8);
}
#[kani::proof]
fn frozen() {
    let raw: [u32; 7] = kani::any();
    let f = Frozen {
        group: Group::Nocl0Data,
        raw,
        bank: 0,
        index: 0,
        direction: Direction::Read,
    };
    let t = f.transfer();
    assert_eq!(t.address as u32, raw[3]);
    assert_eq!(t.address >> 32, u64::from(raw[2] & 65535));
    assert!(t.bytes() > 0 && t.bytes() <= 2048);
    assert_eq!(t.user as u32, raw[6]);
    assert_eq!(t.user >> 32, u64::from(raw[5]));
    assert!(f.progress() < 16);
}
