//! Channel and signal invariants.
use crate::{Caps, Direction, Layout, Routes, Wiring, regs, wire};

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
#[kani::proof]
fn extended() {
    let id: u32 = kani::any();
    let devid: u32 = kani::any();
    if let Ok(c) = Caps::extended(hw::AmbaId(id), devid) {
        assert_eq!(id & 0xfffff, 0xbb922);
        assert!((1..=128).contains(&c.triggers) && (1..=15).contains(&c.channels));
        assert_eq!(c.trigger_mask() == u32::MAX, c.triggers >= 32);
        let wiring = Wiring {
            inputs: kani::any(),
            outputs: 0,
            filtered: 0,
            channels: 1,
        };
        let t: u8 = kani::any();
        kani::assume(t < c.triggers);
        assert_eq!(Routes::new(wiring).raw(Direction::Input, t), 0);
    }
}
/// No trigger register of either arrangement reaches another register.
#[kani::proof]
fn banks() {
    let layout = if kani::any() {
        Layout::Standard
    } else {
        Layout::Extended
    };
    let bank = layout.bank();
    let t: u8 = kani::any();
    kani::assume(t < layout.triggers());
    let input = bank.input.at(usize::from(t), 4).offset;
    let output = bank.output.at(usize::from(t), 4).offset;
    assert!(input < bank.output.offset && output >= bank.output.offset);
    assert!(output < coresight::regs::CLAIMSET.offset);
    for r in [
        bank.control,
        bank.acknowledge,
        bank.set,
        bank.clear,
        bank.pulse,
        bank.triggers_in,
        bank.triggers_out,
        bank.channels_in,
        bank.channels_out,
        bank.gate,
    ] {
        assert!(r.offset != input && r.offset != output);
    }
    assert!(regs::EXTENDED_BANK.set.offset != regs::STANDARD_BANK.set.offset);
}
