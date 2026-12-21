use crate::{Peripheral, fits};
#[kani::proof]
fn address() {
    let (sid, p, r): (u8, u8, u8) = kani::any();
    if let Some(a) = Peripheral::new(sid, p) {
        assert!(sid < 16);
        assert_eq!(a.sid(), sid);
        assert_eq!(a.page(), p);
        assert_eq!(Peripheral::from_id(a.id()), Some(a));
        assert_eq!(a.address(r), u16::from_be_bytes([p, r]));
    } else {
        assert!(sid >= 16);
    }
}
#[kani::proof]
fn range() {
    let off: u8 = kani::any();
    let len: usize = kani::any();
    if fits(off, len) {
        assert!(len > 0 && len <= 8);
        assert!(usize::from(off) + len - 1 < 256);
    } else if len > 0 && len <= 8 {
        assert!(usize::from(off) + len > 256);
    }
}

#[kani::proof]
fn irq_sense() {
    let old: [u8; 3] = kani::any();
    let bit: u8 = kani::any();
    kani::assume(bit < 8);
    let flags: u32 = kani::any();
    if let Some(trigger) = hw::irq::Trigger::from_flags(flags) {
        let mask = 1u8 << bit;
        let [t, h, l] = crate::irq::sense(old, bit, trigger);
        assert_eq!(t & !mask, old[0] & !mask);
        assert_eq!(h & !mask, old[1] & !mask);
        assert_eq!(l & !mask, old[2] & !mask);
        let a: bool = kani::any();
        let b: bool = kani::any();
        assert_eq!(
            trigger.asserted(a, b),
            (t & mask == 0 || a != b) && (if b { h } else { l }) & mask != 0
        );
    }
}
