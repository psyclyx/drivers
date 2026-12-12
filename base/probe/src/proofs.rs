//! Kani proofs for the bounded index and range math.

#![allow(dead_code)]

use crate::fault::place;
use crate::sink::{oldest, slot};
use hw::regmap::Width;

/// For every record count `w` and ring size (2^0..2^12), the slots of the
/// records still held are in bounds and pairwise distinct, and the newest
/// one is the slot just written.
#[kani::proof]
fn ring_slots_in_bounds_and_distinct() {
    let shift: u32 = kani::any();
    kani::assume(shift <= 12);
    let size = 1usize << shift;
    let w: u64 = kani::any();
    kani::assume(w < u64::MAX);
    let held = w - oldest(w, size);
    assert!(held <= size as u64);
    let i: u64 = kani::any();
    let j: u64 = kani::any();
    kani::assume(i < held && j < held && i != j);
    let a = slot(oldest(w, size) + i, size);
    let b = slot(oldest(w, size) + j, size);
    assert!(a < size && b < size);
    assert!(a != b);
    if held > 0 {
        assert_eq!(slot(oldest(w, size) + held - 1, size), slot(w - 1, size));
    }
}

/// `place` moves exactly the overlapping bytes: a byte of the access is
/// the register's byte at the same address, or zero outside it.
#[kani::proof]
fn place_is_bytewise() {
    let at: usize = kani::any();
    let reg: usize = kani::any();
    kani::assume(at < 32 && reg < 32);
    let x: u64 = kani::any();
    let k: usize = kani::any();
    kani::assume(k < 4);
    let width = [Width::W8, Width::W16, Width::W32, Width::W64][k];
    let byte: usize = kani::any();
    kani::assume(byte < width.bytes());
    let got = (place(at, width, reg, x) >> (byte * 8)) as u8;
    let addr = at + byte;
    let want = if addr >= reg && addr < reg + 8 {
        (x >> ((addr - reg) * 8)) as u8
    } else {
        0
    };
    assert_eq!(got, want);
}

/// A `Tally` probe sequence from any hash visits every slot of a table of
/// 2^0..2^12 slots exactly once in its first `size` steps (so a lookup
/// that finds no free slot has seen the whole table).
#[kani::proof]
fn tally_probe_visits_each_slot_once() {
    let shift: u32 = kani::any();
    kani::assume(shift <= 12);
    let size = 1usize << shift;
    let h: u64 = kani::any();
    let i: u64 = kani::any();
    let j: u64 = kani::any();
    kani::assume(i < size as u64 && j < size as u64 && i != j);
    let a = slot(h.wrapping_add(i), size);
    let b = slot(h.wrapping_add(j), size);
    assert!(a < size && b < size);
    assert!(a != b);
}
