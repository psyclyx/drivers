//! Paired address bounds, node slots and metadata.
use crate::{Detail, Kind, Node, wire};
#[kani::proof]
fn aperture() {
    let base: u64 = kani::any();
    let offset: u32 = kani::any();
    if let Some(pa) = wire::address(base, offset) {
        assert_eq!(base + u64::from(offset), u64::from(pa));
        assert_eq!(pa & 0x3fff, 0);
        assert!(pa.checked_add(0x3fff).is_some());
    }
}
#[kani::proof]
fn summary() {
    let node = Node {
        info: kani::any(),
        id: 0,
        address: 0,
    };
    if let Some(slot) = node.slot() {
        let bit = slot.bit().unwrap();
        assert!(slot.bank < 6 && slot.bank != 4);
        assert_eq!(bit.trailing_zeros() as u16, node.logical());
        assert!(bit.is_power_of_two());
    }
}
#[kani::proof]
fn xp() {
    let v: u64 = kani::any();
    let Some(Detail::Xp(x)) = Detail::parse(Kind::Xp, v) else {
        panic!()
    };
    assert!(x.port < 8 && x.opcode < 128);
    assert_eq!(u64::from(x.source), (v >> 5) & 0x7ff);
    assert_eq!(u64::from(x.target), (v >> 48) & 0x7ff);
}
#[kani::proof]
fn array() {
    let v: u64 = kani::any();
    let Some(Detail::Hnf(h)) = Detail::parse(Kind::Hnf, v) else {
        panic!()
    };
    let Some(Detail::Mtsx(m)) = Detail::parse(Kind::Mtsx, v) else {
        panic!()
    };
    assert_eq!(m.source, None);
    assert_eq!(u64::from(h.source.unwrap()), (v >> 4) & 0x7ff);
    assert!(h.set == m.set && h.set < 8192 && h.corrected == m.corrected);
}
