//! Kani bounded proofs for the pure building blocks: the address ring
//! arithmetic, the PM transition table, the wake vote, the element codecs
//! and the image segment count.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p mhi`.

#![allow(dead_code)]

use crate::image::bhie_segments;
use crate::pm::{PmState, TRANSITIONS, Wake, tryset};
use crate::ring::MhiRing;
use crate::wire::{Command, Ee, Element, EvCode, Event, MhiState, Transfer, Tre};

/// A ring of 2..=6 elements at a symbolic aligned base (bounded so
/// `base + len` cannot overflow), with symbolic valid pointers.
fn any_ring() -> MhiRing {
    let elements: u32 = kani::any();
    kani::assume((2..=6).contains(&elements));
    let base: u64 = kani::any();
    kani::assume(base < (1 << 48) && base % 16 == 0);
    let mut r = MhiRing::new(base, elements).unwrap();
    let (a, b): (u32, u32) = (kani::any(), kani::any());
    kani::assume(a < elements && b < elements);
    assert!(r.restore(r.addr_of(a), r.addr_of(b)));
    r
}

/// Free plus used is always one less than the ring, and full means no
/// room (`get_nr_avail_ring_elements()` against `mhi_is_ring_full()`).
#[kani::proof]
fn ring_avail_and_used_partition() {
    let r = any_ring();
    assert_eq!(r.avail() + r.used(), r.elements() - 1);
    assert_eq!(r.is_full(), r.avail() == 0);
    assert_eq!(r.is_empty(), r.used() == 0);
}

/// Adding and deleting keep both pointers valid, and add/del move the
/// counts by exactly one when allowed.
#[kani::proof]
fn ring_add_del_keep_pointers_valid() {
    let mut r = any_ring();
    let (avail, used) = (r.avail(), r.used());
    if kani::any() {
        kani::assume(!r.is_full());
        r.add();
        assert_eq!(r.used(), used + 1);
        assert_eq!(r.avail(), avail - 1);
    } else {
        kani::assume(!r.is_empty());
        r.del();
        assert_eq!(r.used(), used - 1);
    }
    assert!(r.is_valid_ptr(r.rp()) && r.is_valid_ptr(r.wp()));
}

/// `next` of a valid pointer is valid, one element further (mod size),
/// and the pointer/index maps invert.
#[kani::proof]
fn ring_next_and_index() {
    let r = any_ring();
    let i: u32 = kani::any();
    kani::assume(i < r.elements());
    let a = r.addr_of(i);
    assert!(r.is_valid_ptr(a));
    assert_eq!(r.index_of(a), i);
    let n = r.next(a);
    assert!(r.is_valid_ptr(n));
    assert_eq!(r.index_of(n), (i + 1) % r.elements());
    assert_eq!(r.distance(a, n), 1);
    assert_eq!(r.distance(a, a), 0);
}

/// `is_valid_ring_ptr()` accepts exactly the element addresses.
#[kani::proof]
fn ring_valid_ptr_is_exact() {
    let r = any_ring();
    let p: u64 = kani::any();
    let inside = p >= r.base() && p < r.base() + r.len() && (p - r.base()) % 16 == 0;
    assert_eq!(r.is_valid_ptr(p), inside);
}

/// Distances around the ring add up to the ring (or zero).
#[kani::proof]
fn ring_distance_wraps() {
    let r = any_ring();
    let (a, b): (u32, u32) = (kani::any(), kani::any());
    kani::assume(a < r.elements() && b < r.elements());
    let (pa, pb) = (r.addr_of(a), r.addr_of(b));
    let sum = r.distance(pa, pb) + r.distance(pb, pa);
    assert!(sum == 0 || sum == r.elements());
}

fn any_pm() -> PmState {
    let i: u32 = kani::any();
    kani::assume(i < 13);
    PmState(1 << i)
}

/// `mhi_tryset_pm_state()`: the result is `cur` or `to`; DISABLE only
/// moves to POR; the fatal state only to itself or DISABLE; a state that
/// is not a single table bit never moves.
#[kani::proof]
fn pm_table_properties() {
    let (cur, to) = (any_pm(), any_pm());
    let r = tryset(cur, to);
    assert!(r == cur || r == to);
    if cur == PmState::DISABLE {
        assert!(r == PmState::DISABLE || r == PmState::POR);
    }
    if cur == PmState::LD_ERR_FATAL_DETECT {
        assert!(r == cur || r == PmState::DISABLE);
    }
    // The table is indexed by bit.
    let i = 31 - cur.0.leading_zeros() as usize;
    assert_eq!(TRANSITIONS[i].0, cur);
    let junk: u32 = kani::any();
    kani::assume(junk.count_ones() != 1 || junk >= 1 << 13);
    assert_eq!(tryset(PmState(junk), to), PmState(junk));
}

/// The wake vote over four symbolic operations: the doorbell value
/// written alternates 1/0 and matches `is_set`.
#[kani::proof]
#[kani::unwind(5)]
fn wake_vote_alternates() {
    let mut w = Wake::NONE;
    let mut last = 0u64;
    for _ in 0..4 {
        let pm = any_pm();
        let flag: bool = kani::any();
        let r = if kani::any() {
            w.get(flag, pm)
        } else {
            w.put(flag, pm)
        };
        if let Some(v) = r {
            assert_ne!(v, last);
            last = v;
        }
        assert_eq!(w.is_set(), last == 1);
    }
}

/// Commands and transfer elements round-trip through their encodings.
#[kani::proof]
fn command_and_tre_roundtrip() {
    let ch: u8 = kani::any();
    let k: u8 = kani::any();
    let c = match k % 4 {
        0 => Command::Nop,
        1 => Command::Reset(ch),
        2 => Command::Stop(ch),
        _ => Command::Start(ch),
    };
    assert_eq!(Command::decode(c.encode()), Some(c));
    let t = Tre {
        ptr: kani::any(),
        len: kani::any(),
        bei: kani::any(),
        ieot: kani::any(),
        ieob: kani::any(),
        chain: kani::any(),
    };
    assert_eq!(Tre::decode(t.encode()), t);
}

/// A transfer event round-trips, and decoding any element is total.
#[kani::proof]
fn event_codec() {
    let t = Transfer {
        chan: kani::any(),
        ptr: kani::any(),
        len: kani::any(),
        code: EvCode(kani::any()),
    };
    assert_eq!(
        Event::decode(Event::Transfer(t).encode()),
        Event::Transfer(t)
    );
    let s = MhiState(kani::any());
    assert_eq!(
        Event::decode(Event::StateChange(s).encode()),
        Event::StateChange(s)
    );
    let e = Element {
        ptr: kani::any(),
        dword: [kani::any(), kani::any()],
    };
    let _ = Event::decode(e);
}

/// `internal.h`'s EE predicates nest as Linux assumes.
#[kani::proof]
fn ee_predicates_nest() {
    let ee = Ee(kani::any());
    if ee.fw_load_capable() {
        assert!(ee.in_pbl());
    }
    if ee.in_pbl() {
        assert!(ee.power_up_capable() && !ee.in_mission_mode());
    }
}

/// `DIV_ROUND_UP(alloc_size, seg_size)` segments cover the image and no
/// segment is wasted.
#[kani::proof]
fn bhie_segments_cover() {
    let len: usize = kani::any();
    let seg: usize = kani::any();
    kani::assume(len <= 1 << 12 && seg > 0 && seg <= 1 << 12);
    let n = bhie_segments(len, seg).unwrap();
    assert!(n * seg >= len);
    if len > 0 {
        assert!((n - 1) * seg < len);
    }
}
