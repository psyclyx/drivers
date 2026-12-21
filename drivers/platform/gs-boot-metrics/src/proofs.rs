//! Bit partitions, counter wrap and window limits.
use crate::{Config, Interval, Mark, Record, regs::BOOT_METRICS_MAX};

#[kani::proof]
fn all_word_bits() {
    let v: u32 = kani::any();
    let r = Record(v);
    let m = r.mark();
    assert_eq!(Mark::new(m.phase(), m.kind()), Some(m));
    assert_eq!(
        (u32::from(m.phase()) << 29)
            | (u32::from(m.kind()) << 25)
            | ((r.data() as u32) << 23)
            | (r.timestamp().ticks() >> 3),
        v
    );
}

#[kani::proof]
fn marker_bounds() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    if let Some(m) = Mark::new(a, b) {
        assert_eq!(a, m.phase());
        assert_eq!(b, m.kind());
    } else {
        assert!(a > 7 || b > 15);
    }
}

#[kani::proof]
fn counter_wrap() {
    let a = Record(kani::any()).timestamp();
    let b = Record(kani::any()).timestamp();
    let physical = Interval::Counter.between(a, b);
    let linux = Interval::Linux.between(a, b);
    assert_eq!(physical, b.ticks().wrapping_sub(a.ticks()) & 0x03ff_ffff);
    assert!(linux < 0x03ff_fff9);
    assert_eq!(physical - linux, if b.ticks() < a.ticks() { 7 } else { 0 });
    assert_eq!(physical & 7, 0);
}

#[kani::proof]
fn aligned_slots() {
    let cfg = Config {
        offset: kani::any(),
        bytes: kani::any(),
    };
    let n: usize = kani::any();
    kani::assume(n <= BOOT_METRICS_MAX);
    if let Some(slots) = cfg.slots() {
        assert_eq!(cfg.offset & 3, 0);
        if n <= slots {
            assert!(cfg.offset + 8 + n * 4 <= cfg.bytes);
        } else {
            assert!(cfg.bytes - cfg.offset < 8 + n * 4);
        }
    } else {
        assert!(cfg.offset & 3 != 0 || cfg.bytes.saturating_sub(cfg.offset) < 8);
    }
}
