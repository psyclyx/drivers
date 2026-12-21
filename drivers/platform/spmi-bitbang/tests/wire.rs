//! Framing, address validation and pulse counts.
use proptest::prelude::*;
use spmi_bitbang::{
    Address, Invalid,
    wire::{Command, Frame},
};

#[test]
fn opcode_matrix() {
    for (a, n, op, pulses, addr) in [
        (Address::Register(27), 1, 0x5b, 77, &[][..]),
        (Address::Extended(0x87), 16, 0x0f, 365, &[0x87]),
        (Address::Long(0xcd42), 3, 0x32, 149, &[0xcd, 0x42]),
        (Address::Long(0x12f8), 8, 0x37, 239, &[0x12, 0xf8]),
    ] {
        for read in [false, true] {
            let cmd = Command::new(12, a, read, n).unwrap();
            let opcode = if read {
                op + if addr.len() == 2 { 8 } else { 32 }
            } else {
                op
            };
            assert_eq!(cmd.frame().word() >> 1, 0xc00 | opcode);
            assert_eq!(cmd.frame().width(), 13);
            assert_eq!(cmd.frame().word().count_ones() & 1, 1);
            assert_eq!(cmd.address(), addr);
            assert_eq!(cmd.half_periods(), pulses - 2 * u16::from(read));
        }
    }
}
#[test]
fn invalid_register_and_length() {
    for (a, n) in [
        (Address::Register(32), 1),
        (Address::Register(31), 2),
        (Address::Extended(251), 6),
        (Address::Extended(0), 17),
        (Address::Extended(0), 0),
        (Address::Long(0x43ff), 2),
        (Address::Long(0x4300), 9),
        (Address::Long(0x4300), usize::MAX),
    ] {
        assert_eq!(Command::new(0, a, true, n), Err(Invalid::Span.into()));
    }
    assert_eq!(
        Command::new(16, Address::Register(0), false, 1),
        Err(Invalid::Slave(16).into())
    );
}
proptest! {
    #[test]
    fn byte_parity(value:u8,bit in 0..9){
        let frame=Frame::data(value);
        prop_assert_eq!(frame.width(),9);
        prop_assert_eq!(Frame::decode(frame.word()),Some(value));
        prop_assert_eq!(Frame::decode(frame.word()^(1u16<<bit)),None);
        prop_assert_eq!(Frame::decode(frame.word()|512),None);
    }
    #[test]
    fn long_span(sid in 0u8..32, address:u16,read:bool,n in 0usize..20){
        let cmd=Command::new(sid,Address::Long(address),read,n);
        prop_assert_eq!(cmd.is_ok(),sid<=15&&spmi::fits(address as u8,n));
        if let Ok(c)=cmd{
            let code=(c.frame().word()>>1)as u8;
            prop_assert_eq!(code&0xf8,if read{0x38}else{0x30});
            prop_assert_eq!((code&7)as usize+1,n);
            prop_assert_eq!(c.address(),&address.to_be_bytes());
        }
    }
}
