use crate::wire::{self, Entry};
#[kani::proof]
fn channel_ranges() {
    let id: u16 = kani::any();
    let ee: u8 = kani::any();
    let w = wire::offset(id, ee, false);
    let r = wire::offset(id, ee, true);
    assert!(w + 0x10c <= 0x200_0000 && w % 65536 == 0);
    assert!(r + 32 <= 0x8_0000 && r % 128 == 0);
    assert_eq!(w / 65536, (r % 65536) / 128);
}
#[kani::proof]
fn encode() {
    let read: bool = kani::any();
    let reg: u8 = kani::any();
    let len: usize = kani::any();
    kani::assume(spmi::fits(reg, len));
    let v = wire::command(read, reg, len);
    assert_eq!(v >> 27, u32::from(read));
    assert_eq!((v >> 4) & 255, u32::from(reg));
    assert_eq!(1 + (v & 7) as usize, len);
    let map: u32 = kani::any();
    let owner: u32 = kani::any();
    if let Some(e) = Entry::decode(map, owner) {
        assert_eq!(e.page.id(), ((map >> 8) & 4095) as u16);
        assert_eq!(e.irq, map & (1 << 24) != 0);
        assert_eq!(e.owner, u8::try_from(owner % 8).unwrap());
    } else {
        assert_eq!(map, 0);
    }
}
#[kani::proof]
fn sense() {
    let old: [u8; 3] = kani::any();
    let bit: u8 = kani::any();
    kani::assume(bit < 8);
    let v = wire::sense(old, bit, gpio::Trigger::Falling);
    let mask = 1 << bit;
    assert_eq!(v, [old[0] | mask, old[1] & !mask, old[2] | mask]);
}

#[kani::proof]
fn pic_address() {
    let apid: u16 = kani::any();
    let (word, bit) = wire::summary(apid);
    assert!(word < 16);
    assert!(bit.is_power_of_two());
    assert_eq!(
        word * 32 + bit.trailing_zeros() as usize,
        usize::from(apid) % wire::CHANNELS
    );
}

#[kani::proof]
#[kani::unwind(9)]
fn service_each_line_once() {
    let pending: u8 = kani::any();
    let mut mask = pending;
    let mut seen = 0u8;
    while let Some((bit, rest)) = wire::pop(mask) {
        assert!(bit < 8);
        let line = 1u8 << bit;
        assert_eq!(seen & line, 0);
        assert_eq!(rest | line, mask);
        assert_eq!(rest & line, 0);
        seen |= line;
        mask = rest;
    }
    assert_eq!(seen, pending);
}
