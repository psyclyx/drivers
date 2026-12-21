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
