//! Kani harnesses for the bounded codecs. Run with `scripts/kani.sh -p hid`.

use crate::boot::{KeyEvent, KeyEvents, KeyboardReport, MAX_KEY_EVENTS, MouseReport};
use crate::class::{HidDescriptor, Protocol, Request};
use crate::item::{Item, ItemType, Items, global};
use crate::report::{
    Globals, MAX_PUSH, MAX_REPORTS, Report, ReportSizes, ReportType, Scan, ScanError,
};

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

/// One item of the walk of `ReportSizes::scan`, whatever it is and whatever
/// came before: the report and push counts stay inside their arrays, only a
/// `Report ID` makes a descriptor numbered, and only a main item changes the
/// reports. `items_tile_the_input` is about where the items come from.
#[kani::proof]
#[kani::unwind(33)]
#[kani::stub(ReportSizes::add, any_add)]
fn scan_is_total() {
    let mut s = Scan::any();
    let (n, numbered, depth) = (s.out.reports().len(), s.out.numbered(), s.depth);
    let data: [u8; 4] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= data.len());
    let item = Item {
        kind: match kani::any::<u8>() {
            0 => ItemType::Main,
            1 => ItemType::Global,
            2 => ItemType::Local,
            3 => ItemType::Reserved,
            _ => ItemType::Long,
        },
        tag: kani::any(),
        data: &data[..len],
    };
    let global = |tag| item.kind == ItemType::Global && item.tag == tag;
    let done = s.item(item);
    assert!(s.valid());
    assert_eq!(
        s.out.numbered(),
        numbered || global(global::REPORT_ID) && item.value() != 0
    );
    assert!(s.out.reports().len() == n || item.kind == ItemType::Main);
    if done.is_ok() {
        assert_eq!(
            s.depth + usize::from(global(global::POP)),
            depth + usize::from(global(global::PUSH))
        );
    } else {
        assert_eq!(s.depth, depth);
    }
}

/// [`ReportSizes::add`] as far as `scan_adds_a_field` proves it.
fn any_add(s: &mut ReportSizes, _: ReportType, _: u8, _: u32) -> Result<(), ScanError> {
    if kani::any() {
        return Ok(());
    }
    if s.n == MAX_REPORTS {
        return Err(ScanError::TooManyReports);
    }
    s.n += 1;
    Ok(())
}

/// The report that is found has the type and id asked for, and none before it
/// has. If none is found there is none.
#[kani::proof]
#[kani::unwind(33)]
fn scan_finds_a_report() {
    let s = Scan::any().out;
    let (kind, id) = (kani::any(), kani::any());
    let found = s.find(kind, id);
    let i: usize = kani::any();
    kani::assume(i < s.n);
    let same = s.reports[i].kind == kind && s.reports[i].id == id;
    match found {
        Some(at) => assert!(at < s.n && (at != i || same) && (i >= at || !same)),
        None => assert!(!same),
    }
}

/// A field, whatever reports there are: it grows the report found for it or
/// starts one, and touches no other. A report's length counts its id byte
/// exactly when the descriptor is numbered.
#[kani::proof]
fn scan_adds_a_field() {
    let mut s = Scan::any().out;
    let before = s;
    let (at, more): (Option<usize>, Report) = (kani::any(), kani::any());
    kani::assume(at.is_none_or(|at| at < s.n));
    let done = s.add_at(at, more);
    assert!(done.is_ok() == (at.is_some() || before.n < MAX_REPORTS));
    assert_eq!(s.n, before.n + usize::from(at.is_none() && done.is_ok()));
    // Any one report.
    let i: usize = kani::any();
    kani::assume(i < s.n);
    let (old, r) = (before.reports[i], s.reports[i]);
    assert_eq!(s.report_len(&r), r.data_len() + u32::from(s.numbered()));
    if i == before.n {
        assert_eq!(r, more);
    } else if at == Some(i) {
        assert_eq!((r.kind, r.id), (old.kind, old.id));
        assert_eq!(r.bits, old.bits.saturating_add(more.bits));
    } else {
        assert_eq!(r, old);
    }
}

impl Scan {
    /// The walk after any items at all.
    fn any() -> Self {
        let s: Self = kani::any();
        kani::assume(s.valid());
        s
    }
    fn valid(&self) -> bool {
        self.out.n <= MAX_REPORTS && self.depth <= MAX_PUSH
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

/// The key in a slot of one report is reported exactly when the other does
/// not have it, and once: a key that only one report has comes from the first
/// of its slots and from no other.
#[kani::proof]
#[kani::unwind(7)]
fn keyboard_keys_change_once() {
    let (a, b) = (any_keyboard(), any_keyboard());
    let (slot, first): (usize, usize) = (kani::any(), kani::any());
    kani::assume(slot < 6 && first < 6);
    let k = a.keys[slot];
    let found = a.only_here(slot, b);
    if let Some(k) = found {
        assert!(k > 3 && a.has(k) && !b.has(k));
        assert!(first >= slot || a.only_here(first, b) != Some(k));
    } else if k > 3 && !b.has(k) {
        // An earlier slot has the key. The first of them reports it.
        assert!(a.keys[..slot].contains(&k));
    }
}

/// What `keyboard_keys_change_once` proves about a key.
fn any_only_here(a: KeyboardReport, _: usize, b: KeyboardReport) -> Option<u8> {
    let k: Option<u8> = kani::any();
    kani::assume(k.is_none_or(|k| k > 3 && a.has(k) && !b.has(k)));
    k
}

fn any_keyboard() -> KeyboardReport {
    KeyboardReport {
        modifiers: kani::any(),
        keys: kani::any(),
    }
}

/// `push` as far as `keyboard_events_append` proves it, which needs room.
/// Of all the events it leaves any one behind in front, or none, so that a
/// proof about that one is about every event.
fn push_and_pick(ev: &mut KeyEvents, usage: u8, pressed: bool) {
    assert!(ev.len() < MAX_KEY_EVENTS);
    ev.len += 1;
    if kani::any() {
        (ev.events[0].usage, ev.events[0].pressed) = (usage, pressed);
    }
}

/// An event goes behind the ones there are and changes none of them.
#[kani::proof]
#[kani::unwind(21)]
fn keyboard_events_append() {
    let any_event = |_| KeyEvent {
        usage: kani::any(),
        keycode: kani::any(),
        pressed: kani::any(),
    };
    let mut ev = KeyEvents {
        events: core::array::from_fn(any_event),
        len: kani::any(),
    };
    let n = ev.len();
    kani::assume(n < MAX_KEY_EVENTS);
    let i: usize = kani::any();
    kani::assume(i < MAX_KEY_EVENTS);
    let (before, usage, pressed) = (ev.events[i], kani::any(), kani::any());
    ev.push(usage, pressed);
    assert_eq!(ev.as_slice().len(), n + 1);
    assert!(i >= n || ev.as_slice()[i] == before);
    let last = ev.as_slice()[n];
    assert_eq!((last.usage, last.pressed), (usage, pressed));
}

/// Keyboard report diffs: bounded, and every event is a real transition
/// (a press is of a usage in the new report and not in the old one, a
/// release the reverse; modifiers by their bit).
#[kani::proof]
#[kani::unwind(13)]
#[kani::stub(KeyEvents::push, push_and_pick)]
#[kani::stub(KeyboardReport::only_here, any_only_here)]
fn keyboard_diff_transitions() {
    let (old, new) = (any_keyboard(), any_keyboard());
    // The boot layout carries keys 0x00..=0xDD in the array; 0xE0..=0xE7
    // only as modifier bits (HID 1.11 B.1, HUT keyboard page).
    kani::assume(old.keys.iter().chain(new.keys.iter()).all(|&k| k < 0xe0));
    let ev = KeyEvents::diff(&old, &new);
    assert!(ev.len() <= MAX_KEY_EVENTS);
    // Any one of the events. Without one there is no usage.
    let e = ev.events[0];
    if e.usage == 0 {
        return;
    }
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
