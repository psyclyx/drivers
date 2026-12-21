//! Channel and signal invariants.
use crate::{Caps, Direction, Routes, Wiring, wire};

#[kani::proof]
fn identity() {
    let id: u32 = kani::any();
    let devid: u32 = kani::any();
    let arch: u32 = kani::any();
    let kind: u32 = kani::any();
    if let Ok(c) = Caps::decode(hw::AmbaId(id), arch, kind, devid) {
        assert!(c.triggers >= 1 && c.triggers <= 32 && c.channels >= 1 && c.channels <= 15);
        if id & 0xfffff == 0xbb9ed {
            assert_eq!(arch & 0xfff0_ffff, 0x4770_1a14);
            assert_eq!(kind, 0x14);
        }
    }
}
#[kani::proof]
fn assignments() {
    let w = Wiring {
        inputs: kani::any(),
        outputs: kani::any(),
        filtered: kani::any(),
        channels: kani::any(),
    };
    let routes = Routes::new(w);
    let dir = if kani::any() {
        Direction::Input
    } else {
        Direction::Output
    };
    let (trig, ch): (u8, u8) = kani::any();
    if let Ok(v) = routes.assignment(dir, trig, ch, true) {
        assert!(trig < 32 && ch < 16);
        assert_eq!(v, 1 << ch);
        assert_ne!(w.channels & v, 0);
        if dir == Direction::Output {
            assert_eq!(w.filtered & (1 << trig), 0);
            assert_ne!(w.outputs & (1 << trig), 0);
        } else {
            assert_ne!(w.inputs & (1 << trig), 0)
        }
    }
}
#[kani::proof]
fn single_change() {
    let old: u16 = kani::any();
    let ch: u8 = kani::any();
    kani::assume(ch < 16);
    let bit = 1 << ch;
    let set = wire::update(old, bit, true);
    assert_eq!(set & bit, bit);
    assert_eq!(set & !bit, old & !bit);
    assert_eq!(wire::update(set, bit, false), old & !bit);
}
