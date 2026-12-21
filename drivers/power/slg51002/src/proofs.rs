//! Register and event invariants.
use crate::{Events, Faults, Mode, Patch, Rail, Slot, regs};

#[kani::proof]
fn gpio_and_sequence_routing() {
    let pin: u8 = kani::any();
    let seq = Mode::SequenceGpio.route(pin);
    let generic = Mode::Sequence.route(pin);
    let direct = Mode::LdoGpio.route(pin);
    assert_eq!(seq.is_some(), pin < 8);
    assert_eq!(generic.is_some(), pin < 8);
    assert_eq!(direct.is_some(), pin < 4);
    if pin < 8 {
        assert_eq!(seq.unwrap().mask, 1u8 << (pin ^ 4));
        assert_eq!(generic.unwrap().mask, 1u8 << pin);
    }
    if let Some(r) = direct {
        assert_eq!(r.register, regs::GPIO1_CTRL + u16::from(pin));
    }
}

#[kani::proof]
fn slot_isolation() {
    let index: u8 = kani::any();
    let slot = Slot {
        up: kani::any(),
        down: kani::any(),
        min_up: kani::any(),
        min_down: kani::any(),
        max_up: kani::any(),
        max_down: kani::any(),
    };
    if let Ok(p) = slot.patches(index) {
        assert!(index < 6);
        let (reg, mask, bits) = p[3].fields();
        let old: u8 = kani::any();
        assert!((0x1912..=0x1914).contains(&reg));
        assert_eq!(bits & !mask, 0);
        assert_eq!(p[3].merge(old) & !mask, old & !mask);
        assert_eq!((bits >> (4 * (index & 1))) & 3, slot.max_up);
        assert_eq!(bits >> (4 * (index & 1) + 2), slot.max_down);
    }
}

#[kani::proof]
fn channel_geometry() {
    let i: usize = kani::any();
    kani::assume(i < 8);
    let rail = Rail::ALL[i];
    let low: u8 = kani::any();
    let high: u8 = kani::any();
    let r = rail.range(low, high);
    assert_eq!(r.is_some(), low <= high);
    if let Some(r) = r {
        let code = u16::from(kani::any::<u8>());
        assert_eq!(
            r.list(code).is_some(),
            u16::from(low) <= code && code <= u16::from(high)
        );
    }
    assert_eq!(rail.bit(), 1u8 << i);
    assert_eq!(rail.regs().mask, rail.regs().event + 2);
}

#[kani::proof]
fn current_event_respects_mask() {
    let event: u8 = kani::any();
    let mask: u8 = kani::any();
    let i: usize = kani::any();
    kani::assume(i < 8);
    let r = Rail::ALL[i];
    let mut e = Events::default();
    e.rail(r, [event, kani::any(), mask]);
    assert_eq!(
        e.faults(r).contains(Faults::OVER_CURRENT),
        event & 1 == 1 && mask & 1 == 0
    );
    assert_eq!(e.over_current & !r.bit(), 0);
}

#[kani::proof]
fn masked_write_preserves_all_unselected_bits() {
    let original: u8 = kani::any();
    let mask: u8 = kani::any();
    let value: u8 = kani::any();
    let p = Patch::new(0, mask, value);
    assert_eq!(p.merge(original) & mask, value & mask);
    assert_eq!(p.merge(original) & !mask, original & !mask);
}
