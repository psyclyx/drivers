//! Bounded proofs of fields, identities and calibration.
use crate::{Calibration, Field, regs, revision};

#[kani::proof]
fn fields_stay_in_place() {
    let f = Field(kani::any());
    let (register, value): (u16, u16) = (kani::any(), kani::any());
    let new = f.set(register, value);
    assert_eq!(new & !f.mask(), register & !f.mask());
    assert_eq!(f.set(new, f.get(new)), new);
    // The field reads back what fits in it.
    assert_eq!(f.get(new), value & (f.mask() >> f.shift()));
}

#[kani::proof]
fn identities_do_not_overflow() {
    if let Some(d) = revision::Detected::decode(kani::any(), kani::any()) {
        assert_eq!(revision::Variant::new(d.revision), Some(d.variant));
        if d.variant == crate::Variant::Tfa986x {
            let trim = revision::Trim {
                trimmed: kani::any(),
                narrow: kani::any(),
                locked: kani::any(),
                kind: kani::any(),
            };
            let id = revision::product(d.revision, trim);
            assert!(matches!(id & 0xff, 0x64..=0x66));
            assert_eq!(id & 0xff == 0x66, !trim.trimmed);
        }
    }
}

#[kani::proof]
fn calibration_round_trips() {
    let c = Calibration {
        resistance: kani::any(),
        resonance: kani::any(),
    };
    if let Some(code) = c.code() {
        let flags = regs::CUSTINFO.set(regs::MTPEX, code);
        let back = Calibration::decode(flags, c.resistance).unwrap();
        assert_eq!(back.resistance, c.resistance);
        // Odd frequencies round down.
        assert_eq!(back.resonance, c.resonance.map(|f| f & !1));
    }
}
