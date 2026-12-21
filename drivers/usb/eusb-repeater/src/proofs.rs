//! Register and mask safety.
use crate::Tune;

#[kani::proof]
fn only_mode_and_tuning_bytes() {
    let reg: u8 = kani::any();
    let t = Tune::byte(reg, kani::any());
    assert_eq!(
        t.field().is_some(),
        matches!(reg,0x50|0x70..=0x73|0x77..=0x79)
    );
}

#[kani::proof]
fn bounded_fields_and_preserved_bits() {
    let t = Tune {
        reg: 0x71,
        value: kani::any(),
        shift: kani::any(),
        mask: kani::any(),
    };
    let old: u8 = kani::any();
    if let Some(new) = t.apply(old) {
        assert!(t.mask != 0 && t.shift < 8);
        let mask = u16::from(t.mask) << t.shift;
        assert!(mask <= 255);
        assert_eq!((new ^ old) & !(mask as u8), 0);
        assert_eq!((new >> t.shift) & t.mask, t.value);
    }
}
