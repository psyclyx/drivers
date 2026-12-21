//! Bit-exact address, length and page invariants.
use crate::{Chip, Geometry, wire::MAX_IO};
use i2c::Addr;

fn chip() -> Chip {
    match kani::any::<u8>() {
        0 => Chip::C01,
        1 => Chip::C02,
        2 => Chip::C04,
        3 => Chip::C08,
        4 => Chip::C16,
        5 => Chip::C32,
        6 => Chip::C64,
        7 => Chip::C128,
        8 => Chip::C256,
        9 => Chip::C512,
        10 => Chip::C1024,
        _ => Chip::C2048,
    }
}

#[kani::proof]
fn bank_address_partition() {
    let c = chip();
    let g = Geometry::new(c, Addr::new(0x50), 1, 128).unwrap();
    let offset: u32 = kani::any();
    kani::assume(offset < c.bytes());
    let chunk = g.chunk(offset, 1, false).unwrap();
    let bank = u32::from(chunk.target.raw() - 0x50);
    assert!(bank < u32::from(c.banks()));
    assert_eq!(
        (bank << (c.address_len() * 8)) + u32::from(chunk.index),
        offset
    );
    assert_eq!(chunk.prefix().len(), usize::from(c.address_len()));
    assert_eq!(chunk.len, 1);
}

#[kani::proof]
fn write_cannot_wrap() {
    let c = chip();
    if let Ok(g) = Geometry::new(c, Addr::new(0x50), kani::any(), kani::any()) {
        let at: u32 = kani::any();
        let len: usize = kani::any();
        if let Ok(p) = g.chunk(at, len, true) {
            assert!(p.len > 0 && p.len <= len && p.len <= MAX_IO);
            assert!(u32::from(p.index) + p.len as u32 <= c.bank_size());
            assert!(at + p.len as u32 <= c.bytes());
        }
    }
}

#[kani::proof]
fn page_is_preserved() {
    let page: u16 = kani::any();
    if let Ok(g) = Geometry::new(Chip::C08, Addr::new(0x50), page, 128) {
        let at: u32 = kani::any();
        if let Ok(p) = g.chunk(at, kani::any(), true) {
            let last = at + p.len as u32 - 1;
            assert_eq!(at & !u32::from(page - 1), last & !u32::from(page - 1));
        }
    }
}

#[kani::proof]
fn range_check_never_wraps() {
    let c = chip();
    let g = Geometry::new(c, Addr::new(0x50), 1, 128).unwrap();
    let offset: u32 = kani::any();
    let len: usize = kani::any();
    assert_eq!(
        g.check(offset, len).is_ok(),
        u128::from(offset) + len as u128 <= u128::from(c.bytes())
    );
}
