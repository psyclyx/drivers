//! Bounded register-field proofs.
use crate::{
    Chip, Mode,
    supply::{Descriptor, Rail},
};
#[kani::proof]
fn all_fields_round_trip() {
    let mask: u8 = kani::any();
    kani::assume(matches!(mask, 3 | 12 | 48 | 192 | 128));
    let byte: u8 = kani::any();
    let field = Descriptor {
        rail: Rail::Ldo(1),
        range: regulator::LinearRange::new(0, 0, 63, 1),
        selector: 0,
        control: 0,
        mask,
    };
    let mode = field.decode(byte);
    assert_eq!(field.encode(mode), Some(byte & mask));
    assert_eq!(mode == Mode::Off, byte & mask == 0);
}
#[kani::proof]
fn event_boundaries() {
    let bits: u64 = kani::any();
    let chip = if kani::any() {
        Chip::S2mpg14
    } else {
        Chip::S2mpg15
    };
    let e = crate::Events {
        chip,
        bits,
        key: [None; 2],
    };
    assert_eq!(e.power_warnings() & !4095, 0);
    if chip == Chip::S2mpg14 {
        assert!(e.overcurrent() < 512);
        assert_eq!(e.ntc(), (0, 0));
    }
}

/// The RTC wake gate never moves another source or any reserved bit.
#[kani::proof]
fn independent_alarm_masks() {
    use crate::calendar::Slot;
    let slot = if kani::any() { Slot::A0 } else { Slot::A1 };
    let mask: u64 = kani::any();
    let enabled: bool = kani::any();
    let next = slot.with_irq(mask, enabled);
    assert_eq!(slot.source() & Chip::S2mpg14.sources(), slot.source());
    assert_eq!(slot.source().count_ones(), 1);
    assert_eq!(Slot::A0.source() & Slot::A1.source(), 0);
    assert_eq!(next & slot.source() != 0, enabled);
    assert_eq!(next & !slot.source(), mask & !slot.source());
}

#[kani::proof]
fn retained_bits() {
    use crate::calendar::Retained;
    let raw: u8 = kani::any();
    let r = Retained::decode(raw);
    assert_eq!(r.intersects(Retained::USB), raw & 1 != 0);
    assert_eq!(r.intersects(Retained::OVERCURRENT), raw & 16 != 0);
    assert_eq!(r.0, raw & 0x11);
}

#[kani::proof]
#[kani::unwind(3)]
fn warning_order() {
    let mut low: u8 = kani::any();
    let mut high: u8 = kani::any();
    let next: [u8; 2] = kani::any();
    kani::assume(low > high && next[0] > next[1]);
    for (reg, value) in crate::ntc::warning_order(high, next) {
        match reg {
            0x4d => low = value,
            0x3d => high = value,
            _ => unreachable!(),
        }
        assert!(low > high);
    }
    assert_eq!([low, high], next);
}

#[kani::proof]
fn thermistor_masks() {
    use crate::ntc::{Delivery, Watch};
    let id: u8 = kani::any();
    kani::assume(id < 8);
    let old: u64 = kani::any();
    let arm_hot: bool = kani::any();
    let arm_cold: bool = kani::any();
    let watch = Watch {
        raw: 1,
        temperature: 0,
        window: thermal::Window::default(),
        hot: if arm_hot {
            Delivery::Interrupt
        } else {
            Delivery::Poll
        },
        cold: if arm_cold {
            Delivery::Interrupt
        } else {
            Delivery::Disabled
        },
    };
    let enabled = watch.enables(id, old);
    let bits = 0x0101_0000_0000_0000u64 << id;
    assert_eq!((old ^ enabled) & !bits, 0);
    let events = crate::Events {
        chip: Chip::S2mpg15,
        bits: enabled,
        key: [None; 2],
    };
    let (hot, cold) = events.ntc();
    assert_eq!(hot & (1 << id) != 0, arm_hot);
    assert_eq!(cold & (1 << id) != 0, arm_cold);
}
