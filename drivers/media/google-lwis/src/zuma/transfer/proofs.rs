//! Frame identity spans polling, split IRQ and live rearm.
use super::{Family, Frame};

#[kani::proof]
fn generations_preserve_ownership_and_never_wrap() {
    let old = Frame(kani::any(), kani::any(), Family::Capture(kani::any()));
    match old.next() {
        Ok(new) => {
            assert!(new.serial() > old.serial());
            assert_eq!(new.1, old.1);
            assert_eq!(new.2, old.2);
        }
        Err(_) => assert_eq!(old.serial(), u64::MAX),
    }
}
