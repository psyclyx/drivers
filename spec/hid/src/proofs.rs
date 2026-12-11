//! Kani harnesses for the bounded codecs. Run with `scripts/kani.sh -p hid`.

use crate::boot::{KeyEvents, KeyboardReport, MAX_KEY_EVENTS, MouseReport};
use crate::class::{HidDescriptor, Protocol, Request};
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

/// The HID descriptor fix-up: a parsed descriptor's report length is
/// 1..=4096, and `bNumDescriptors` agrees with `bLength`.
#[kani::proof]
fn hid_descriptor_fixup() {
    let raw: [u8; 9] = kani::any();
    if let Some(h) = HidDescriptor::parse(&raw[..]) {
        assert!(h.report_length >= 1 && h.report_length <= 4096);
        let blen = usize::from(raw[0]);
        assert!(blen >= 9 && h.num_descriptors >= 1);
        // Either the declared count was consistent, or it was recomputed.
        assert_eq!(usize::from(h.num_descriptors), (blen - 9) / 3 + 1);
    }
}

/// Keyboard report diffs: bounded, and every event is a real transition
/// (a press is of a usage in the new report and not in the old one, a
/// release the reverse; modifiers by their bit).
#[kani::proof]
#[kani::unwind(21)]
fn keyboard_diff_transitions() {
    let old = KeyboardReport {
        modifiers: kani::any(),
        keys: kani::any(),
    };
    let new = KeyboardReport {
        modifiers: kani::any(),
        keys: kani::any(),
    };
    // The boot layout carries keys 0x00..=0xDD in the array; 0xE0..=0xE7
    // only as modifier bits (HID 1.11 B.1, HUT keyboard page).
    kani::assume(old.keys.iter().chain(new.keys.iter()).all(|&k| k < 0xe0));
    let ev = KeyEvents::diff(&old, &new);
    assert!(ev.len() <= MAX_KEY_EVENTS);
    for e in ev.as_slice() {
        if e.usage >= 224 {
            let bit = 1u8 << (e.usage - 224);
            assert_eq!(new.modifiers & bit != 0, e.pressed);
            assert_eq!(old.modifiers & bit != 0, !e.pressed);
        } else {
            assert!(e.usage > 3);
            assert_eq!(new.has(e.usage), e.pressed);
            assert_eq!(old.has(e.usage), !e.pressed);
        }
    }
}

/// Mouse reports decode any byte string without panicking and keep only
/// the five button bits.
#[kani::proof]
fn mouse_report_total() {
    let raw: [u8; 8] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 8);
    let m = MouseReport::parse(&raw[..n]);
    assert!(m.buttons <= 0x1f);
    if n >= 4 {
        assert_eq!(m.to_bytes()[1..], raw[1..4]);
    }
}
