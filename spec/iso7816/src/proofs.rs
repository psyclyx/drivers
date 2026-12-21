use crate::{
    Command, Form, Status,
    t1::{Address, Checksum, Control},
};
#[kani::proof]
fn control() {
    let raw = kani::any();
    if let Ok(c) = Control::decode(raw) {
        assert_eq!(c.bits(), raw);
    }
    if let Ok(address) = Address::decode(raw) {
        assert_eq!(address.bits(), raw);
        assert_eq!(address.reversed().reversed(), address);
    }
    if let Ok(n) = Checksum::Crc.size(raw) {
        assert!(n <= crate::t1::MAX_BLOCK);
        assert_eq!(Checksum::Lrc.size(raw), Ok(n - 1));
    }
}
#[kani::proof]
#[kani::unwind(9)]
fn crc() {
    let value: u16 = kani::any();
    let byte: u8 = kani::any();
    let mut slow = value ^ u16::from(byte);
    for _ in 0..8 {
        slow = (slow >> 1) ^ if slow & 1 != 0 { 0x8408u16 } else { 0 };
    }
    assert_eq!(slow, hw::crc16::extend(value, &[byte]));
}
#[kani::proof]
fn lengths() {
    let byte: u8 = kani::any();
    let status = Status {
        sw1: 0x61,
        sw2: byte,
    };
    let value = status.more().unwrap();
    assert!(value > 0 && value <= 256);
    assert_eq!(u32::from(value), Form::Short.le(byte.into()));
    let raw = kani::any();
    let value = Form::Extended.le(raw);
    assert!(value > 0 && value <= 65536);
    assert_eq!(value as u16, raw);
}
#[kani::proof]
#[kani::unwind(12)]
fn compact_command() {
    let bytes: [u8; 10] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= bytes.len());
    if let Ok(command) = Command::parse(&bytes[..n]) {
        assert_eq!(command.size(), Ok(n));
        let mut encoded = [0; 10];
        assert_eq!(command.encode(&mut encoded), Ok(n));
        assert_eq!(bytes[..n], encoded[..n]);
    }
}
