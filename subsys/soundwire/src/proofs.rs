//! Packing and addressing invariants.
use crate::{Address, Alert, Bank, Frame, Id, Port, Timing, wire::Field};
#[kani::proof]
fn page_selection() {
    let reg: u32 = kani::any();
    let paging: bool = kani::any();
    if let Some(a) = Address::new(reg, paging) {
        assert_eq!(a.full(), reg);
        assert_eq!(a.page().is_some(), paging && reg >= 0x8000);
        if a.page().is_some() {
            assert_ne!(a.reg() & 0x8000, 0);
        }
    } else {
        assert!(reg >= 0x8000_0000 || !paging && reg >= 0x1_0000);
    }
}
#[kani::proof]
fn identity() {
    let raw: u64 = kani::any();
    if let Some(id) = Id::from_raw(raw) {
        assert_eq!(id.raw(), Some(raw));
        assert_eq!(id.part, (raw >> 8) as u16);
        assert_eq!(id.manufacturer, (raw >> 24) as u16);
    } else {
        assert!(raw >> 48 != 0);
    }
}
#[kani::proof]
fn port_regions() {
    let p: u8 = kani::any();
    if let Some(p) = Port::new(p) {
        let z = p.register(Bank::Zero, Field::Channels);
        let a = p.register(Bank::One, Field::Channels);
        assert_eq!(z + 0x10, a);
        assert!(a < 0xf00 && z > p.prepare());
        assert!(p.register(Bank::One, Field::Lane) < p.base() + 256);
    } else {
        assert!(p == 0 || p > 14);
    }
}
#[kani::proof]
fn interval_width() {
    let mut t = Timing::new(kani::any(), kani::any());
    t.full = kani::any();
    if let Some(code) = t.interval_code() {
        assert_eq!(u32::from(code) + 1, t.interval);
        assert!(t.full || code <= 255);
    } else {
        assert!(t.interval == 0 || t.interval > 65_536 || (!t.full && t.interval > 256));
    }
}
#[kani::proof]
fn frame_fields() {
    let raw: u8 = kani::any();
    if let Some(frame) = Frame::decode(raw) {
        assert!(frame.rows() >= 48 && frame.rows() <= 256);
        assert!(frame.columns() >= 2 && frame.columns() <= 16);
        assert_eq!(frame.encode(), raw);
        assert!(frame.bits() <= 4096);
    } else {
        assert!(raw >> 3 == 15 || raw >> 3 >= 24);
    }
}
#[kani::proof]
fn interrupt_fields() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let e = Alert::decode(a, b, kani::any());
    assert_eq!(e.causes, a & 7);
    assert_eq!(e.ports & 15, u16::from((a >> 3) & 15));
    assert!(e.ports < 1 << 15);
    if a & 128 == 0 {
        assert!(e.ports < 16);
    }
    if b & 128 == 0 {
        assert!(e.ports < 1 << 11);
    }
}

#[kani::proof]
#[kani::unwind(9)]
fn channel_peer() {
    let channels: u8 = kani::any();
    let manager: u8 = kani::any();
    let bit: u8 = kani::any();
    if let Some(i) = crate::route::peer(channels, manager, bit) {
        assert!(i < 8 && bit < 8);
        assert_ne!(manager & (1 << i), 0);
        assert_eq!(
            (channels & ((1 << bit) - 1)).count_ones(),
            (manager & ((1 << i) - 1)).count_ones()
        );
    } else if channels.count_ones() == manager.count_ones() && bit < 8 {
        assert_eq!(channels & (1 << bit), 0);
    }
}

#[kani::proof]
#[kani::unwind(2)]
fn crossing_rejected() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let x: u8 = kani::any();
    let y: u8 = kani::any();
    kani::assume(a < 8 && b < 8 && x < 8 && y < 8 && a != x && b != y);
    assert_eq!(
        crate::route::ordered(1 << a, 1 << b, 1 << x, 1 << y),
        (a < x) == (b < y)
    );
}
