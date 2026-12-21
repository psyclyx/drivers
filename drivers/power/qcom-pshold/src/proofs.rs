//! Firmware field encodings.
use crate::{Mode, Reason, Request};
#[kani::proof]
fn reason() {
    let v: u32 = kani::any();
    if let Some(reason) = Reason::decode(v) {
        assert_eq!(reason.imem(), v);
        assert!(reason.stored() <= 6);
    }
    let id: u8 = kani::any();
    assert_eq!(
        Reason::decode(Reason::Oem(id).imem()),
        Some(Reason::Oem(id))
    );
}
#[kani::proof]
fn warm() {
    let forced: bool = kani::any();
    let retained: bool = kani::any();
    let value = Reason::decode(kani::any());
    let mode = Request::reboot(value, forced, retained).mode;
    assert_eq!(mode == Mode::Warm, forced || (value.is_some() && !retained));
    assert_ne!(mode, Mode::Shutdown);
}
#[kani::proof]
fn scm() {
    let r = crate::wire::deassert();
    assert_eq!(r.arginfo(), 1);
    assert_eq!(r.words()[0], 0);
    assert_eq!(r.mode, scm::Mode::Fast);
}
