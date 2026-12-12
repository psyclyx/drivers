//! Kani harnesses for the pure index math and codecs
//! (`scripts/kani.sh -p ath11k`).

use crate::regs::{BAR_LEN, WINDOW_ENABLE_BIT, WINDOW_RANGE_MASK, WINDOW_START};
use crate::srng::{DstRing, Geometry, SrcRing};
use crate::window::{Window, WindowMap, page};
use crate::wire::ce::{DstDesc, MAX_ADDR, SrcDesc, StatusDesc};
use crate::wire::htc::Frame;

fn any_geometry() -> Geometry {
    let entry: u32 = kani::any();
    let entries: u32 = kani::any();
    kani::assume(entry >= 1 && entry <= 4);
    kani::assume(entries >= 2 && entries <= 8);
    Geometry::new(entry, entries).unwrap()
}

fn any_ptr(g: Geometry) -> u32 {
    let i: u32 = kani::any();
    kani::assume(i < g.entries());
    i * g.entry()
}

/// A source ring from any reachable pointer triple: every operation keeps
/// the pointers on entry boundaries in range, never frees more than
/// `entries - 1` slots, and only claims a slot when one is free.
#[kani::proof]
#[kani::unwind(10)]
fn src_ring_operations_keep_invariants() {
    let g = any_geometry();
    let (hp, tp, reap) = (any_ptr(g), any_ptr(g), any_ptr(g));
    let mut r = SrcRing::from_parts(g, hp, tp, reap).unwrap();
    let free = r.num_free();
    assert!(free < g.entries());
    match kani::any::<u8>() % 3 {
        0 => {
            if let Some(at) = r.next_entry() {
                assert!(free >= 1);
                assert_eq!(at, hp);
                assert_eq!(r.hp(), g.next(hp));
                assert_eq!(r.num_free(), free - 1);
            } else {
                assert_eq!(free, 0);
            }
        }
        1 => {
            if let Some(at) = r.next_reaped() {
                assert_eq!(at, hp);
                assert_ne!(hp, reap);
            }
        }
        _ => {
            if let Some(at) = r.reap_next() {
                assert_eq!(at, g.next(reap));
                assert_ne!(at, tp);
            }
        }
    }
    assert!(g.valid(r.hp()) && g.valid(r.reap_hp()) && g.valid(r.cached_tp()));
}

/// A device pointer is taken only if it is one of the ring's.
#[kani::proof]
fn set_tp_accepts_exactly_valid_pointers() {
    let g = any_geometry();
    let mut r = SrcRing::new(g);
    let p: u32 = kani::any();
    let ok = r.set_tp(p);
    assert_eq!(ok, p < g.size() && p % g.entry() == 0);
    if !ok {
        assert_eq!(r.cached_tp(), 0);
    }
    let mut d = DstRing::new(g);
    if d.set_hp(p) {
        assert!(g.valid(p) && p != 0);
    }
}

/// A destination ring hands out at most what the device published, in
/// order.
#[kani::proof]
#[kani::unwind(10)]
fn dst_ring_consumes_what_was_produced() {
    let g = any_geometry();
    let (tp, hp) = (any_ptr(g), any_ptr(g));
    let mut r = DstRing::from_parts(g, tp, hp).unwrap();
    let avail = r.num_avail();
    assert!(avail < g.entries());
    match r.next_entry() {
        Some(at) => {
            assert_eq!(at, tp);
            assert_eq!(r.num_avail(), avail - 1);
        }
        None => assert_eq!(avail, 0),
    }
}

/// Every SoC address below 32 MiB routes to a BAR offset inside the 2 MiB
/// BAR, and the page the window shows plus the offset is the address.
#[kani::proof]
fn window_route_reaches_the_address() {
    let offset: u32 = kani::any();
    kani::assume(offset < 0x0200_0000);
    let cur: u32 = kani::any();
    kani::assume(cur < 0x4_0000);
    let static_map: bool = kani::any();
    let map = WindowMap {
        static_map,
        umac_base: 0x00a0_0000,
        ce_base: 0x01b8_0000,
        mhi_alias: false,
    };
    let mut w = Window::new(map);
    // Reach `cur` as the register value through `apply`.
    w.apply(crate::window::Route {
        bar: 0,
        select: Some(WINDOW_ENABLE_BIT | cur),
    });
    let r = w.route(offset);
    assert!((r.bar as usize) < BAR_LEN);
    if offset < WINDOW_START {
        assert_eq!(r.bar, offset);
        assert!(r.select.is_none());
    } else {
        let start = w.window_start(offset);
        let shown = if start == 2 * WINDOW_START {
            page(map.ce_base)
        } else if start == 3 * WINDOW_START {
            page(map.umac_base)
        } else {
            r.select.map_or(w.current(), |v| v & !WINDOW_ENABLE_BIT) & 0x3f
        };
        assert_eq!((shown << 19) | (r.bar & WINDOW_RANGE_MASK), offset);
    }
}

/// CE descriptors round-trip for every field value.
#[kani::proof]
fn ce_descriptors_round_trip() {
    let addr: u64 = kani::any();
    kani::assume(addr <= MAX_ADDR);
    let s = SrcDesc {
        addr,
        len: kani::any(),
        meta: kani::any(),
        byte_swap: kani::any(),
        gather: kani::any(),
    };
    assert_eq!(SrcDesc::decode(&s.encode()), s);
    let d = DstDesc { addr };
    assert_eq!(DstDesc::decode(&d.encode()), d);
    let loop_cnt: u8 = kani::any();
    kani::assume(loop_cnt < 16);
    let st = StatusDesc {
        len: kani::any(),
        meta: kani::any(),
        ring_id: kani::any(),
        loop_cnt,
        byte_swap: kani::any(),
    };
    assert_eq!(StatusDesc::decode(&st.encode()), st);
}

/// An adversarial HTC frame of up to 16 bytes never panics the parser and
/// every range it returns lies inside the frame.
#[kani::proof]
fn htc_frame_parse_is_bounded() {
    let b: [u8; 16] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 16);
    if let Ok(f) = Frame::parse(&b[..len]) {
        assert!(f.payload.0 <= f.payload.1);
        assert!(
            f.payload.1 <= f.trailer.0 || f.trailer.0 == f.trailer.1 || f.payload.1 == f.trailer.0
        );
        assert!(f.trailer.0 <= f.trailer.1 && f.trailer.1 <= len);
    }
}
