//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-rmi4`. Whole register descriptors and
//! sequences of the mapping table are covered by proptests
//! (`tests/prop.rs`): both are loops over unbounded input.

use crate::wire::map::{Entry, SIZE, Table};
use crate::wire::pdt::{self, Function};
use crate::wire::{MAX_CONTACTS, bytes_for, f03, f11, f12, gpio};

/// Every entry of every page lies in its page, and decoding it keeps every
/// address there.
#[kani::proof]
fn a_page_keeps_its_functions() {
    let page: u8 = kani::any();
    let i: u8 = kani::any();
    if let Some(at) = pdt::address(page, i) {
        assert!(at >> 8 == u16::from(page));
        assert!(at & 0xff >= pdt::LAST && at & 0xff <= pdt::FIRST);
    }
    let b: [u8; pdt::ENTRY] = kani::any();
    if let Some(f) = Function::decode(page, b) {
        assert!(f.data >> 8 == u16::from(page) && f.control as u8 == b[2]);
        assert!(f.sources <= 7 && f.version <= 3);
    }
}

/// Masks of any function never overflow and have as many bits as it has
/// sources, as long as they fit.
#[kani::proof]
fn masks_are_total() {
    let f = Function {
        sources: kani::any(),
        first: kani::any(),
        ..Function::default()
    };
    kani::assume(f.sources <= 7);
    let m = f.mask();
    if f.first <= 57 {
        assert!(m.count_ones() == u32::from(f.sources));
    }
    assert!(f.sources == 0 || f.first >= 64 || m & f.first_mask() != 0);
}

/// An entry survives the way into the pad, and serves what it was made for.
#[kani::proof]
fn an_entry_serves_its_transfer() {
    let (at, n, write): (u16, u8, bool) = kani::any();
    let e = Entry::new(at, n, write);
    assert!(Entry::decode(e.encode()) == e);
    assert!(e.serves(at, n, write));
    // An empty entry never does.
    if n > 0 {
        assert!(!Entry::default().serves(at, n, write));
    }
}

/// What has just been put into the table is found, and a place that is
/// about to be replaced is not used.
#[kani::proof]
#[kani::unwind(9)]
fn the_table_finds_what_it_has() {
    let mut t = Table::default();
    let (at, n, write): (u16, u8, bool) = kani::any();
    kani::assume(n > 0);
    assert!(t.find(at, n, write).is_none());
    let i = t.take_next();
    assert!(usize::from(i) < SIZE && t.find(at, n, write).is_none());
    t.set(i, Entry::new(at, n, write));
    assert!(t.find(at, n, write) == Some(i));
}

/// The queue of the pass-through always fits its buffer.
#[kani::proof]
fn the_queue_fits() {
    let p = f03::Port::decode(kani::any());
    assert!(usize::from(p.query2) <= f03::MAX_QUERY2);
    assert!(usize::from(p.queue(kani::any())) <= f03::MAX_QUEUE);
}

/// The queries of an F11 always end, and never ask for more than four
/// bytes: every step goes forward, whatever the pad says.
#[kani::proof]
#[kani::unwind(14)]
fn f11_queries_end() {
    let mut q = f11::Queries::new(kani::any());
    for _ in 0..11 {
        let Some((at, n)) = q.next() else { break };
        assert!(n <= 4 && at <= 30);
        q.take(&kani::any::<[u8; 4]>()[..n]);
    }
    assert!(q.next().is_none());
    assert!(q.found.data_len() <= f11::MAX_DATA);
}

/// The last contact of a full F11 report: no state or byte panics, and a
/// position stays in twelve bits.
#[kani::proof]
#[kani::unwind(12)]
fn f11_contacts_are_total() {
    let mut b = [0; f11::MAX_DATA];
    b[2] = kani::any();
    let last: [u8; f11::CONTACT] = kani::any();
    b[f11::MAX_DATA - f11::CONTACT..].copy_from_slice(&last);
    let t = f11::touches(&b, MAX_CONTACTS as u8, None);
    if let Some(c) = t[MAX_CONTACTS - 1] {
        assert!(c.x < 1 << 12 && c.y < 1 << 12 && c.wx < 16 && c.wy < 16);
    }
}

/// The next register is there, is not before the place where the search
/// begins, and none between them is left out.
#[kani::proof]
#[kani::unwind(34)]
fn the_next_register_is_there() {
    let p = f12::Presence::any();
    let from: u16 = kani::any();
    kani::assume(from <= 256);
    let other: u8 = kani::any();
    let next = p.next(from);
    if let Some(r) = next {
        assert!(p.has(r) && u16::from(r) >= from);
    }
    if u16::from(other) >= from && next.is_none_or(|r| other < r) {
        assert!(!p.has(other));
    }
}

/// Any of the registers that are there: no less than what the proof above
/// says of the real one.
fn any_next(p: &f12::Presence, _: u16) -> Option<u8> {
    let r = kani::any();
    kani::any_where(|found: &bool| !*found || p.has(r)).then_some(r)
}

/// Any byte in any state of a structure never panics, and leads to such a
/// state again: so this holds for structures of every length. What a byte
/// ends is a register that is present.
#[kani::proof]
#[kani::stub(f12::Presence::next, any_next)]
#[kani::unwind(9)]
fn a_structure_takes_any_bytes() {
    let p = f12::Presence::any();
    assert!(f12::Structure::new(p).is_sound());
    let mut s = f12::Structure::any(p);
    if let Some(i) = s.push(kani::any()) {
        assert!(p.has(i.register));
    }
    assert!(s.is_sound());
}

/// The controls of every F30 fit, and the directions and levels are inside
/// them.
#[kani::proof]
fn f30_controls_fit() {
    let f = gpio::F30::decode(kani::any());
    assert!(f.controls() <= gpio::F30_CONTROLS);
    if f.gpio() {
        assert!(f.direction() + 2 * bytes_for(f.pins) <= f.controls());
    }
}

/// Nothing is down while every pin is high, and a clickpad has at most one
/// button of its own.
#[kani::proof]
#[kani::unwind(8)]
fn buttons_are_low() {
    let k = gpio::Keys::new(kani::any(), true, kani::any());
    assert!(k.down(0xff) == gpio::Buttons::default());
    assert!(k.down(kani::any()).pad <= 1 && k.stick() <= 3);
}
