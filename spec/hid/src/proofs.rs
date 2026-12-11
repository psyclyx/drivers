//! Kani harnesses for the bounded codecs. Run with `scripts/kani.sh -p hid`.

use crate::boot::{KeyboardReport, MouseReport};
use crate::class::{Protocol, Request};
use crate::item::{ItemType, Items};
use crate::report::{ReportSizes, ReportType};

/// The item tokenizer over any 6 bytes: terminates, and its items tile
/// the input exactly (each item's data starts right after its prefix, the
/// next item right after its data), or it stops at a truncated tail.
#[kani::proof]
#[kani::unwind(8)]
fn items_tile_the_input() {
    let b: [u8; 6] = kani::any();
    let mut at = 0usize;
    for it in Items::new(&b) {
        match it {
            Ok(i) => {
                let head = if i.kind == ItemType::Long { 3 } else { 1 };
                at += head + i.data.len();
                assert!(at <= b.len());
            }
            Err(t) => {
                assert_eq!(t.0, at);
                at = b.len();
            }
        }
    }
    assert_eq!(at, b.len());
}

/// `ReportSizes::scan` over any 4 bytes never panics, a report's length
/// counts its id byte exactly when the descriptor is numbered (the buffer
/// size over them is the proptests': it multiplies the solver's work).
#[kani::proof]
#[kani::unwind(6)]
fn scan_is_total() {
    let b: [u8; 4] = kani::any();
    if let Ok(s) = ReportSizes::scan(&b) {
        for r in s.reports() {
            assert_eq!(s.report_len(r), r.data_len() + u32::from(s.numbered()));
        }
    }
}

/// Report types, requests and protocols decode what they encode, and
/// nothing else.
#[kani::proof]
fn class_codes_roundtrip() {
    let b: u8 = kani::any();
    if let Some(t) = ReportType::from_bits(b) {
        assert_eq!(t.bits(), b & 3);
        assert_eq!(ReportType::from_bits(t.bits()), Some(t));
    } else {
        assert_eq!(b & 3, 0);
    }
    if let Some(r) = Request::from_usb(b) {
        assert_eq!(r.usb(), b);
    }
    if let Some(p) = Protocol::from_byte(b) {
        assert_eq!(p as u8, b);
    }
}

/// Every boot keyboard report survives encode/decode, and a mouse report
/// decodes its buttons to the five defined bits.
#[kani::proof]
fn boot_reports_roundtrip() {
    let r = KeyboardReport {
        modifiers: kani::any(),
        keys: kani::any(),
    };
    assert_eq!(KeyboardReport::parse(&r.to_bytes()[..]), r);
    let raw: [u8; 4] = kani::any();
    let m = MouseReport::parse(&raw[..]);
    assert_eq!(m.buttons & !0x1f, 0);
    assert_eq!(m.to_bytes()[1..], raw[1..]);
}
