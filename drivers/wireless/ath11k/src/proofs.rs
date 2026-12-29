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

/// Firmware memory placement: for any request of up to three segments
/// (sizes up to 64 KiB, any type) over two buffers, every placed segment
/// lies inside one buffer, on the family's alignment, disjoint from the
/// others; segments the family does not provide get address zero.
/// One harness per family (the alignment is then a constant); the two are
/// every case of the body.
#[kani::proof]
#[kani::unwind(4)]
fn fwmem_placement_is_disjoint_aligned_inside_ath11k() {
    fwmem_placement(false);
}

/// See [`fwmem_placement_is_disjoint_aligned_inside_ath11k`].
#[kani::proof]
#[kani::unwind(4)]
fn fwmem_placement_is_disjoint_aligned_inside_ath12k() {
    fwmem_placement(true);
}

fn fwmem_placement(ath12k: bool) {
    use crate::fwmem::{ATH11K_ALIGN, ATH12K_ALIGN, Placement, Rules, place};
    use crate::quirks::Family;
    use crate::wire::qmi::{MemGrant, MemSeg};
    let rules = Rules {
        family: if ath12k {
            Family::Ath12k
        } else {
            Family::Ath11k
        },
        align: if ath12k { ATH12K_ALIGN } else { ATH11K_ALIGN },
        max_chunk: 0x8000,
    };
    let n: usize = kani::any();
    kani::assume(n <= 3);
    let mut segs = [MemSeg::default(); 3];
    for s in &mut segs {
        let size: u32 = kani::any();
        kani::assume(size <= 0x1_0000);
        *s = MemSeg {
            size,
            ty: kani::any(),
        };
    }
    // Two disjoint buffers below 4 GiB.
    let (b0, l0, gap, l1): (u32, u32, u32, u32) = kani::any();
    kani::assume(l0 <= 0x4_0000 && l1 <= 0x4_0000 && gap <= 0x4_0000 && b0 <= 0x1000_0000);
    let b0 = u64::from(b0);
    let b1 = b0 + u64::from(l0) + u64::from(gap);
    let bufs = [(b0, u64::from(l0)), (b1, u64::from(l1))];
    let mut used = [0u64; 2];
    let mut out = [MemGrant::default(); 3];
    if let Ok(Placement::Placed) = place(&segs[..n], &bufs, &rules, &mut used, &mut out) {
        for i in 0..n {
            let g = out[i];
            assert_eq!((g.size, g.ty), (segs[i].size, segs[i].ty));
            if !rules.provides(g.ty) {
                assert_eq!(g.addr, 0);
                continue;
            }
            assert_eq!(g.addr % rules.align, 0);
            let end = g.addr + u64::from(g.size);
            assert!(bufs.iter().any(|&(b, l)| g.addr >= b && end <= b + l));
            for j in 0..i {
                let h = out[j];
                if rules.provides(h.ty) {
                    assert!(end <= h.addr || g.addr >= h.addr + u64::from(h.size));
                }
            }
        }
    }
}

/// A `REQUEST_MEM_IND` of up to 24 adversarial body bytes never panics
/// the decoder, and what it returns has no more segments than fit. In
/// three parts, each over what the one before allows: here the frame,
/// whose payload is the body; in [`mem_request_value_is_inside`] the
/// search for the TLV; in [`mem_request_decode_is_bounded`] its decoder.
#[kani::proof]
#[kani::unwind(9)]
fn mem_request_frame_is_the_body() {
    let mut b = [0u8; 31];
    let body: [u8; 24] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 24);
    b[0] = 4;
    b[3] = 0x35;
    b[5] = len as u8;
    b[7..7 + 24].copy_from_slice(&body);
    if let Ok(m) = qmi::Message::parse(&b[..7 + len]) {
        assert_eq!(m.header, qmi::Header::indication(0x35));
        assert_eq!(m.payload.len(), len);
        assert_eq!(m.payload.as_ptr(), b[7..].as_ptr());
    }
}

/// The value [`Message::last`](qmi::Message::last) finds lies in the body
/// behind a TLV header, whether or not the whole body frames.
#[kani::proof]
#[kani::unwind(9)]
fn mem_request_value_is_inside() {
    let body: [u8; 24] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 24);
    let m = mem_request(&body[..len]);
    if let Ok(Some(v)) = m.last(kani::any()) {
        let at = v.as_ptr().addr() - m.payload.as_ptr().addr();
        assert!(at >= 3 && at + v.len() <= len);
    }
}

fn mem_request(payload: &[u8]) -> qmi::Message<'_> {
    qmi::Message {
        header: qmi::Header::indication(0x35),
        payload,
    }
}

/// Any answer [`mem_request_value_is_inside`] allows. (`'a: 'a` gives it
/// the generics of the method it stands in for.)
fn any_value<'a: 'a>(m: qmi::Message<'a>, _: u8) -> qmi::Result<Option<&'a [u8]>> {
    if kani::any() {
        return Err(qmi::Error::Field);
    }
    let (at, n): (usize, usize) = (kani::any(), kani::any());
    kani::assume(at >= 3 && at <= m.payload.len() && n <= m.payload.len() - at);
    Ok(kani::any::<bool>().then(|| &m.payload[at..at + n]))
}

/// The decoder over any value in any body: see
/// [`mem_request_frame_is_the_body`].
#[kani::proof]
#[kani::unwind(4)]
#[kani::stub(qmi::Message::last, any_value)]
fn mem_request_decode_is_bounded() {
    use crate::wire::qmi::MemRequest;
    let body: [u8; 24] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 24);
    if let Ok(r) = MemRequest::decode(&mem_request(&body[..len])) {
        assert!(r.segs().len() * 9 + 4 <= len);
    }
}

/// The `board-2.bin` IE walk (`ath11k_core_fetch_board_data_api_n()`'s
/// loop) over any body of up to 20 adversarial bytes never panics, and
/// every IE it yields lies inside the body.
#[kani::proof]
#[kani::unwind(4)]
fn board_ie_walk_is_bounded() {
    let b: [u8; 20] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 20);
    for ie in crate::wire::board::ies(&b[..len]) {
        if let Ok((at, _, data)) = ie {
            assert!(at + 8 + data.len() <= len);
        }
    }
}
