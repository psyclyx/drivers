//! The two secure IO calls use value arguments and the fast convention.
use proptest::prelude::*;
use scm::{Mode, io};

proptest! {
    #[test]
    fn framing(addr: u64, value: u32) {
        let r = io::read(addr);
        let w = io::write(addr, value);
        prop_assert_eq!(r.command.id(), 0x0200_0501);
        prop_assert_eq!(w.command.id(), 0x0200_0502);
        for (req, len) in [(r, 1), (w, 2)] {
            prop_assert_eq!(req.arginfo(), len);
            prop_assert_eq!(req.mode, Mode::Fast);
            prop_assert_eq!(req.words()[0], addr);
            prop_assert!(req.words()[len as usize..].iter().all(|&w| w == 0));
        }
        prop_assert_eq!(w.words()[1], u64::from(value));
    }
}
