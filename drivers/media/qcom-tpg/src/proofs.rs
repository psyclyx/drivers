//! Invariants of geometry, blanking, mux and payload fields.
use crate::{Blanking, Config, Pattern, Slot};
use csi2::{Lanes, Phy, Raw};

#[kani::proof]
fn packed_raw10_bounds() {
    let width = kani::any::<u16>();
    let height = kani::any::<u16>();
    let byte = kani::any::<u8>();
    let slot = Slot {
        width,
        height,
        raw: Raw::Bits10,
        pattern: Pattern::User(byte),
    };
    let r = slot.words();
    assert_eq!(
        r.is_ok(),
        width > 0 && width % 4 == 0 && width <= 52428 && height > 0 && height <= 16383
    );
    if let Ok([size, dt, payload]) = r {
        assert_eq!(size as u16, height);
        assert_eq!((size >> 16) as u16, width);
        assert_eq!(dt, 0x2b);
        assert_eq!(payload >> 16, 2);
        assert_eq!((payload >> 4) as u8, byte);
        assert_eq!(payload & 15, 5);
    }
}

#[kani::proof]
fn blanking_limits() {
    let b = Blanking {
        horizontal: kani::any(),
        vertical: kani::any(),
        vbi: kani::any(),
    };
    assert_eq!(b.word().is_ok(), b.horizontal < 4096 && b.vertical < 4096);
    if let Ok(word) = b.word() {
        assert_eq!(word & 4095, u32::from(b.horizontal));
        assert_eq!(word >> 12, u32::from(b.vertical));
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn source_fields() {
    let index = kani::any::<u8>();
    let vc = kani::any::<u8>();
    let lanes = Lanes::new(Phy::Cphy, &[1, 0, 2]).unwrap();
    let slot = Slot {
        width: 8,
        height: 64,
        raw: Raw::Bits12,
        pattern: Pattern::Bars,
    };
    let p = Config::new(index, lanes, vc, slot).plan();
    assert_eq!(p.is_ok(), index < 32 && vc < 16);
    if let Ok(plan) = p {
        assert_eq!(plan.ctrl, 0x2f);
        assert_eq!(plan.mux, 1u32 << index);
        assert_eq!(plan.vc[0], u32::from(vc));
    }
}

/// Channel slots of 1.0.4 never alias each other or the interrupt block.
#[kani::proof]
fn v14_slots_are_disjoint() {
    use crate::v14::regs as v14;
    let pick = || {
        let (vc, dt, field): (usize, usize, usize) = kani::any();
        kani::assume(vc < 4 && dt < 4 && field < 3);
        ((vc, dt, field), v14::dt(vc, dt, field).offset)
    };
    let (a, x) = pick();
    let (b, y) = pick();
    assert_eq!(a == b, x == y);
    assert!(x >= v14::VC0_DT.offset && x < v14::TOP_IRQ_STATUS.offset);
    let vc: usize = kani::any();
    kani::assume(vc < 4);
    for reg in [v14::VC_CFG0, v14::VC_LFSR_SEED, v14::VC_THROTTLE] {
        assert_ne!(reg.at(vc, 0x60).offset, x);
    }
}
