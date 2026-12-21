//! Pin layout and grouped wake sources.
use crate::{Pin, Settings, Trigger};
#[kani::proof]
fn layout() {
    let n: u8 = kani::any();
    if let Ok(pin) = Pin::new(n) {
        assert!(pin.index() < 3);
        assert_eq!(pin.bit().count_ones(), 1);
        assert_ne!(pin.group() & pin.bit(), 0);
        assert_eq!(pin.group().count_ones() == 2, pin.intid() == Some(292));
        if let Some(parent) = pin.intid() {
            assert!((32..1020).contains(&parent));
        }
    } else {
        assert!(n >= 96);
    }
}
#[kani::proof]
fn paired() {
    let n: u8 = kani::any();
    kani::assume(n == 93 || n == 94);
    let pin = Pin::new(n).unwrap();
    let a = Pin::new(93).unwrap();
    let b = Pin::new(94).unwrap();
    let mut image = Settings::default();
    image.configure(pin, Trigger::Both, true);
    assert!(image.enable.has(a) && image.enable.has(b));
    assert!(image.falling.has(a) && image.rising.has(b));
    assert!(!image.polarity.has(a) && !image.polarity.has(b));
}
