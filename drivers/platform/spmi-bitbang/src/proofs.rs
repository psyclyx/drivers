//! Address, count and parity invariants.
use crate::wire::{Address, Command, Frame};
#[kani::proof]
fn single_bit_detection() {
    let byte: u8 = kani::any();
    let frame = Frame::data(byte);
    let bit: u8 = kani::any();
    kani::assume(bit < 9);
    assert_eq!(Frame::decode(frame.word()), Some(byte));
    assert_eq!(Frame::decode(frame.word() ^ (1 << bit)), None);
}
#[kani::proof]
fn long_register() {
    let sid: u8 = kani::any();
    let reg: u16 = kani::any();
    let read: bool = kani::any();
    let n: usize = kani::any();
    let cmd = Command::new(sid, Address::Long(reg), read, n);
    assert_eq!(
        cmd.is_ok(),
        sid <= 15 && n > 0 && n <= 8 && n + usize::from(reg as u8) <= 256
    );
    if let Ok(c) = cmd {
        let frame = c.frame();
        assert_eq!(frame.width(), 13);
        assert_eq!(frame.word().count_ones() & 1, 1);
        assert_eq!(frame.word() >> 9, u16::from(sid));
        let code = (frame.word() >> 1) as u8;
        assert_eq!(code & 0xf8, if read { 0x38 } else { 0x30 });
        assert_eq!(usize::from(code & 7) + 1, n);
        assert_eq!(c.address(), &reg.to_be_bytes());
        assert!((111..=239).contains(&c.half_periods()));
    }
}
#[kani::proof]
fn short_register() {
    let sid: u8 = kani::any();
    let reg: u8 = kani::any();
    let read: bool = kani::any();
    let n: usize = kani::any();
    let ext: bool = kani::any();
    let address = if ext {
        Address::Extended(reg)
    } else {
        Address::Register(reg)
    };
    if let Ok(c) = Command::new(sid, address, read, n) {
        assert!(sid < 16 && n > 0 && n <= 16 && usize::from(reg) + n <= 256);
        let code = (c.frame().word() >> 1) as u8;
        assert_eq!(c.frame().word().count_ones() & 1, 1);
        if ext {
            assert_eq!(code & 0xf0, if read { 0x20 } else { 0 });
            assert_eq!(usize::from(code & 15) + 1, n);
            assert_eq!(c.address(), &[reg]);
        } else {
            assert_eq!(n, 1);
            assert_eq!(code & 0xe0, if read { 0x60 } else { 0x40 });
            assert_eq!(code & 31, reg);
            assert!(c.address().is_empty());
        }
        assert!((75..=365).contains(&c.half_periods()));
    }
}
