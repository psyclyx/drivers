//! Valid interrupt masks.
#[kani::proof]
fn one_hot() {
    let i: u8 = kani::any();
    if let Some(m) = crate::channel(i) {
        assert!(i < 16);
        assert_eq!(m.count_ones(), 1);
        assert_eq!(m.trailing_zeros(), u32::from(i));
    } else {
        assert!(i >= 16);
    }
}

#[kani::proof]
fn interrupt_bank() {
    use crate::Half;
    let bits: u16 = kani::any();
    let old: u32 = kani::any();
    let (selected, unused) = if kani::any() {
        (Half::High, Half::Low)
    } else {
        (Half::Low, Half::High)
    };
    let word = (old & !selected.place(u16::MAX)) | selected.place(bits);
    assert_eq!(selected.extract(word), bits);
    assert_eq!(unused.extract(word), unused.extract(old));
    assert_eq!(unused.extract(selected.place(bits)), 0);
}
