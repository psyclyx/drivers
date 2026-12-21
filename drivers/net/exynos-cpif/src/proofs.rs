//! Queue geometry, peer ownership, table bounds and shared bitfields.
use crate::{
    ApFields, Field, Pair, Region,
    legacy::{Cursors, advance, distance},
};
use hw::{Bits, Field as Bits32};

#[kani::proof]
fn circular_arithmetic() {
    let cap: u32 = kani::any();
    let off: u32 = kani::any();
    let len: u32 = kani::any();
    kani::assume(cap > 1 && off < cap && len < cap);
    let end = advance(cap, off, len);
    assert!(end < cap);
    assert_eq!(distance(cap, off, end), len);
}
#[kani::proof]
fn peer_ownership() {
    let sample = || u32::from(kani::any::<u16>());
    let cap = sample();
    let (tx, rx, consumed, produced) = (sample(), sample(), sample(), sample());
    kani::assume(cap > 1 && tx < cap && rx < cap && consumed < cap && produced < cap);
    let mut c = Cursors {
        tx,
        rx,
        consumed,
        produced,
    };
    let p = Pair {
        cursors: 0,
        buffers: 16,
        tx: cap,
        rx: cap,
    };
    let (tail, head) = (sample(), sample());
    if let Ok(o) = c.update(p, tail, head) {
        assert_eq!(o.space + o.pending, cap - 1);
        assert_eq!(
            o.pending + distance(cap, consumed, tail),
            distance(cap, consumed, tx)
        );
        assert_eq!(
            o.received,
            distance(cap, rx, produced) + distance(cap, produced, head)
        );
        assert!(o.received < cap);
        assert_eq!(c.consumed, tail);
        assert_eq!(c.produced, head);
    } else {
        assert_eq!(c.consumed, consumed);
        assert_eq!(c.produced, produced);
    }
}
#[kani::proof]
fn area_bounds() {
    let r = Region {
        offset: kani::any(),
        bytes: kani::any(),
    };
    let off: u32 = kani::any();
    let len: usize = kani::any();
    if let Ok(at) = r.check(off, len) {
        assert!(len > 0);
        assert_eq!(at, r.offset as usize + off as usize);
        assert!(at + len <= (r.offset + r.bytes) as usize);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn update_preserves_other_bits() {
    let f = Bits32::new(11, 5);
    let a = ApFields {
        detect: Some(f),
        host: Some(Bits32::new(0, 4)),
        ..ApFields::NONE
    };
    let word: u32 = kani::any();
    let value: u32 = kani::any();
    if let Ok(updated) = a.update(word, Field::Detect, value) {
        assert_eq!(updated.get(f), value);
        assert_eq!(updated & !f.mask(), word & !f.mask());
    } else {
        assert!(value > 31);
    }
}
