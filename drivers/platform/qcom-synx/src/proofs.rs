//! What holds for every region, handle and status.
use crate::layout::{COUNTS, KEY, Layout, TABLE, encode, failed, index, join};
use crate::{ENTRIES, Handle, message, parse, status};

/// Entries lie in the region, and do not touch each other or the bitmap:
/// each ends before the next begins, and the last before the end. Here for the
/// usual sizes; `every_size` in `layout.rs` counts through all others.
#[kani::proof]
fn entries_are_apart() {
    let (len, custom): (usize, u32) = (kani::any(), kani::any());
    kani::assume(len <= 1 << 24 && (custom == 0 || custom == 64));
    let Ok(l) = Layout::new(len, custom) else {
        return;
    };
    let i: u16 = kani::any();
    kani::assume((i as usize) < ENTRIES - 1);
    let end = |i| l.entry(i) + (KEY + 2) * 4;
    assert!(TABLE >= ENTRIES / 8 && l.entry(0) == TABLE && l.stride % 4 == 0);
    assert!(end(i) <= l.entry(i + 1) && end(ENTRIES as u16 - 1) <= len);
    assert!(COUNTS < KEY);
}

/// A handle names its entry, and nothing else is one.
#[kani::proof]
fn handles_name_entries() {
    let (i, core): (u16, u32) = (kani::any(), kani::any());
    kani::assume(core < 8);
    let real = i != 0 && (i as usize) < ENTRIES;
    assert_eq!(index(encode(i, core)), real.then_some(i));
    let h: u32 = kani::any();
    if let Some(i) = index(h) {
        assert!(i != 0 && (i as usize) < ENTRIES);
        assert_eq!(encode(i, h >> 16 & 15), h);
    }
}

/// A join that has seen an end is never active again, and a failure stays
/// one whatever comes after, in any order.
#[kani::proof]
fn joins_keep_failures() {
    let (have, a, b): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    kani::assume(a > status::ACTIVE && b > status::ACTIVE);
    let one = join(join(have, a), b);
    assert!(one != status::ACTIVE || have > status::ACTIVE);
    if failed(have) || failed(a) || failed(b) {
        assert!(failed(one));
    }
    assert_eq!(failed(one), failed(join(join(have, b), a)));
}

/// Messages carry what was put into them.
#[kani::proof]
fn messages_round_trip() {
    let (h, s): (u32, u32) = (kani::any(), kani::any());
    assert_eq!(parse(message(Handle(h), s)), (Handle(h), s));
}

/// An error keeps its meaning on the way to the hardware fences and back.
#[kani::proof]
fn errors_round_trip() {
    let s: u32 = kani::any();
    kani::assume(s >= status::SUCCESS);
    assert_eq!(status::from_hardware(status::to_hardware(s)), s);
}
