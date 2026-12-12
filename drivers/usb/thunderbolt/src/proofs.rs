//! Kani bounded proofs for the pure functions: the checksum table, route
//! arithmetic, the control-packet field codecs and answer matching, the
//! ring descriptor, the configuration-space layouts, the NHI interrupt and
//! vector index math, HopID allocation, dual-link pairing, the buffer
//! allocation parser and the credit and USB3 bandwidth arithmetic.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p thunderbolt`. Symbolic lengths are bounded with
//! `kani::assume` before they index anything, and loops carry an explicit
//! `#[kani::unwind(n)]`.

#![allow(dead_code)]

use crate::regs::{REG_INT_THROTTLING_RATE_INTERVAL_MASK, REG_INT_VEC_ALLOC_REGS};
use crate::ring::{Dir, interrupt_index, interrupt_regs, ivr_slot, notify_regs, throttle};
use crate::topology::{MAX_TRACKED_HOPID, Port, TB_PATH_MIN_HOPID};
use crate::wire::config::{
    AdapterHeader, AdapterType, Hop, RouterHeader, dual_links, switch_next_cap,
};
use crate::wire::crc;
use crate::wire::ctl::{
    Address, Answer, ErrorPkg, EventPkg, Header, Packet, PkgType, Request, Space,
};
use crate::wire::desc::Desc;
use crate::wire::route::Route;
use crate::wire::usb4::{
    Allowed, BufferAlloc, Credits, USB4_DATA_DWORDS, available_credits, mbps_to_usb3_bw,
    pcie_hop_credits, usb3_scale,
};

/// The byte table equals the bit-at-a-time definition, for every seed and
/// every two-byte input.
#[kani::proof]
#[kani::unwind(9)]
fn crc_table_equals_bitwise() {
    let seed: u32 = kani::any();
    let data: [u8; 2] = kani::any();
    assert_eq!(crc::update(seed, &data), crc::update_bitwise(seed, &data));
}

/// The CRC is incremental: one byte at a time is the whole.
#[kani::proof]
#[kani::unwind(3)]
fn crc_is_incremental() {
    let seed: u32 = kani::any();
    let (a, b): (u8, u8) = (kani::any(), kani::any());
    assert_eq!(
        crc::update(crc::update(seed, &[a]), &[b]),
        crc::update(seed, &[a, b])
    );
}

/// Going down through any adapter and back up is the identity, the new
/// router is one level deeper and its route names the adapter at the old
/// depth; the header halves round trip.
#[kani::proof]
fn route_down_and_up() {
    let raw: u64 = kani::any();
    let port: u8 = kani::any();
    let Some(r) = Route::new(raw) else { return };
    assert_eq!(Route::from_halves(r.hi(), r.lo()), r);
    if let Some(d) = r.downstream(port) {
        assert!(port > 0 && port < 64);
        assert_eq!(d.depth(), r.depth() + 1);
        assert_eq!(d.port_at(r.depth()), port);
        assert_eq!(d.parent(), Some(r));
        assert_eq!(d.last_port(), Some(port));
        assert!(r.reaches(d));
        assert!(d.depth() <= 6);
    }
}

/// The address dword round trips every field value.
#[kani::proof]
fn address_round_trips() {
    let w: u32 = kani::any();
    let a = Address::decode(w);
    assert_eq!(a.encode(), w);
    assert_eq!(Address::decode(a.encode()), a);
}

/// The header, error and event packets round trip; a reply header has the
/// reply marker.
#[kani::proof]
fn header_and_event_packets_round_trip() {
    let w: [u32; 3] = kani::any();
    let h = Header::decode([w[0], w[1]]);
    assert_eq!(Header::decode(h.encode()), h);
    let e = ErrorPkg::decode(w);
    assert_eq!(ErrorPkg::decode(e.encode()), e);
    let ev = EventPkg::decode(w);
    assert_eq!(EventPkg::decode(ev.encode()), ev);
    let route = Route::from_halves(w[0], w[1]);
    assert_eq!(
        Header::decode(Header::reply(route).encode()).unknown,
        crate::wire::ctl::REPLY
    );
}

/// A read's own well-formed answer matches; one with another sequence
/// number does not; any error packet fails it.
#[kani::proof]
fn answers_match_like_linux() {
    let raw: u64 = kani::any();
    kani::assume(raw >> 54 == 0);
    let route = Route::new(raw).unwrap();
    let a = Address::decode(kani::any());
    // Two data dwords: a concrete packet length (the codecs do not
    // depend on it beyond the length check).
    kani::assume(a.zero == 0 && a.length == 2);
    let expect = Request::Read { route, addr: a }.expect().unwrap();
    let h = Header::reply(route).encode();
    let mut w = [h[0], h[1], a.encode(), kani::any(), kani::any()];
    let p = Packet::from_words(PkgType::Read, &w).unwrap();
    assert_eq!(expect.answer(&p), Answer::Ok);
    let seq: u8 = kani::any();
    kani::assume(seq < 4 && seq != a.seq);
    w[2] = a.with_seq(seq).encode();
    let p = Packet::from_words(PkgType::Read, &w).unwrap();
    assert_eq!(expect.answer(&p), Answer::NoMatch);
    let e: [u32; 3] = kani::any();
    let mut ep = ErrorPkg::decode(e);
    ep.header.unknown = crate::wire::ctl::REPLY;
    let p = Packet::from_words(PkgType::Error, &ep.encode()).unwrap();
    assert!(matches!(expect.answer(&p), Answer::Failed(_)));
}

/// Frame decoding of up to 12 bytes never panics.
#[kani::proof]
#[kani::unwind(13)]
fn frame_decode_is_total() {
    let bytes: [u8; 12] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 12);
    let eof: u8 = kani::any();
    let _ = crate::wire::ctl::decode(&bytes[..len], eof);
}

/// The descriptor's dword round trips; a posted TX descriptor carries its
/// length and type and is never completed.
#[kani::proof]
fn descriptor_round_trips() {
    let phys: u64 = kani::any();
    let w: u32 = kani::any();
    let d = Desc::from_word(phys, w);
    assert_eq!(d.word(), w);
    assert_eq!(Desc::decode(&d.encode()), d);
    let (len, t): (u16, u8) = (kani::any(), kani::any());
    kani::assume(len < 0x1000 && t < 16);
    let p = Desc::post(phys, Some((len, t, t)), kani::any());
    assert!(!p.is_completed());
    assert_eq!((p.length, p.eof, p.sof), (len, t, t));
}

/// `tb_regs_hop` round trips every bit; the router header is a fixed
/// point after one decode; the adapter header too.
#[kani::proof]
fn config_layouts_round_trip() {
    let h: [u32; 2] = kani::any();
    assert_eq!(Hop::decode(h).encode(), h);
    let r: [u32; 5] = kani::any();
    let rh = RouterHeader::decode(r);
    assert_eq!(RouterHeader::decode(rh.encode()), rh);
    let a: [u32; 8] = kani::any();
    let ah = AdapterHeader::decode(a);
    assert_eq!(AdapterHeader::decode(ah.encode()), ah);
    assert_eq!(AdapterType::from_raw(ah.kind).raw(), ah.kind);
}

/// A router capability walk step never names a `next` at or past the
/// limit.
#[kani::proof]
fn switch_caps_terminate() {
    let w: [u32; 2] = kani::any();
    if let Some(c) = switch_next_cap(w) {
        assert!(c.next < crate::wire::config::VSE_CAP_OFFSET_MAX);
    }
}

/// Interrupt bits of TX and RX rings never collide, lie inside the enable
/// and notify registers, and have a vector slot of their own.
#[kani::proof]
fn interrupt_index_math() {
    let hop_count: u16 = kani::any();
    kani::assume(hop_count >= 1 && hop_count <= 1023);
    let (a, b): (u16, u16) = (kani::any(), kani::any());
    kani::assume(a < hop_count && b < hop_count);
    let ta = interrupt_index(a, Dir::Tx, hop_count);
    let rb = interrupt_index(b, Dir::Rx, hop_count);
    assert_ne!(ta, rb);
    assert!((rb as usize) < interrupt_regs(hop_count) * 32);
    assert!((rb as usize) < notify_regs(hop_count) * 32);
    let (reg, shift) = ivr_slot(rb);
    assert!(shift <= 28 && shift % 4 == 0);
    assert_eq!(reg as u32 * REG_INT_VEC_ALLOC_REGS + shift / 4, rb);
    let ns: u32 = kani::any();
    let t = throttle(ns);
    assert!(t <= REG_INT_THROTTLING_RATE_INTERVAL_MASK);
    if ns <= 0xffff * 256 {
        assert!(t as u64 * 256 >= ns as u64);
    }
}

/// A HopID allocation is in the requested range, at or above 8 off the
/// NHI, at most the adapter's maximum, and not handed out twice.
#[kani::proof]
fn hopid_allocation_in_range() {
    let max: u16 = kani::any();
    kani::assume(max <= 80);
    let mut p = Port::from_header(
        1,
        AdapterHeader {
            kind: AdapterType::Lane.raw(),
            max_in_hop_id: max,
            max_out_hop_id: max,
            ..AdapterHeader::default()
        },
    );
    let (min, cap): (u16, u16) = (kani::any(), kani::any());
    let first = p.alloc_hopid(true, min, Some(cap));
    if let Some(h) = first {
        assert!(h >= min.max(TB_PATH_MIN_HOPID) && h <= max && h <= MAX_TRACKED_HOPID);
        assert!(cap > max || h <= cap);
        assert!(p.hopid_used(true, h));
        assert_ne!(p.alloc_hopid(true, h, Some(h)), Some(h));
        p.release_hopid(true, h);
        assert_eq!(p.alloc_hopid(true, h, Some(h)), Some(h));
    }
}

/// Dual links pair adjacent lane adapters symmetrically.
#[kani::proof]
#[kani::unwind(9)]
fn dual_links_are_symmetric() {
    let lanes: [bool; 8] = kani::any();
    let max: usize = kani::any();
    kani::assume(max < 8);
    let d = dual_links(&lanes, max);
    let i: usize = kani::any();
    kani::assume(i < 8);
    if let Some(p) = d[i] {
        let p = p as usize;
        assert!(p < 8 && d[p] == Some(i as u8));
        assert!(lanes[i] && lanes[p] && i.abs_diff(p) == 1);
        assert!(i >= 1 && i <= max && p <= max);
    }
}

/// The buffer allocation parser reads only the entries the metadata
/// counts and rejects a count past the 16 data dwords.
#[kani::proof]
#[kani::unwind(17)]
fn buffer_alloc_parse_is_bounded() {
    let metadata: u32 = kani::any();
    let data: [u32; USB4_DATA_DWORDS] = kani::any();
    match BufferAlloc::parse(metadata, &data) {
        Some(_) => assert!((metadata & 0xff) as usize <= USB4_DATA_DWORDS),
        None => assert!((metadata & 0xff) as usize > USB4_DATA_DWORDS),
    }
}

/// PCIe and DMA credits never exceed what the adapter can spare, and a
/// PCIe hop with allocation gets at least the minimum or nothing.
#[kani::proof]
fn credits_are_bounded() {
    let (total, ctl): (u16, u16) = (kani::any(), kani::any());
    kani::assume(total < 1024 && ctl < 16);
    let c = Credits {
        allocation: true,
        max_usb3: kani::any(),
        min_dp_aux: kani::any(),
        min_dp_main: kani::any(),
        max_pcie: kani::any(),
        max_dma: kani::any(),
    };
    kani::assume(
        c.max_usb3 < 256
            && c.min_dp_aux < 8
            && c.min_dp_main < 64
            && c.max_pcie < 128
            && c.max_dma < 64,
    );
    let (credits, _) = available_credits(total, ctl, &c, Allowed::ALL);
    assert!(i32::from(credits) <= (i32::from(total) - i32::from(ctl)).max(0));
    if let Some(h) = pcie_hop_credits(true, false, Some((c.max_pcie, credits))) {
        assert!(h >= crate::wire::usb4::TB_MIN_PCIE_CREDITS && h <= c.max_pcie);
    }
}

/// The USB3 scale always fits the 12-bit bandwidth fields.
#[kani::proof]
#[kani::unwind(42)]
fn usb3_scale_fits() {
    let mbps: u32 = kani::any();
    kani::assume(mbps <= 200_000);
    let s = usb3_scale(mbps).unwrap();
    assert!(mbps_to_usb3_bw(mbps, s) < 4096);
}

/// Every configuration `reduce_bandwidth()` picks fits both adapters and
/// the budget; it finds one whenever the smallest fits.
#[kani::proof]
#[kani::unwind(13)]
fn dp_reduction_fits() {
    const RATES: [u32; 4] = [1620, 2700, 5400, 8100];
    let (ir, or): (usize, usize) = (kani::any(), kani::any());
    let (il, ol): (u32, u32) = (kani::any(), kani::any());
    kani::assume(ir < 4 && or < 4 && il < 3 && ol < 3);
    let max: u32 = kani::any();
    kani::assume(max <= 40_000);
    let (ir, or, il, ol) = (RATES[ir], RATES[or], 1u32 << il, 1u32 << ol);
    match crate::wire::dp::reduce_bandwidth(max, ir, il, or, ol) {
        Some((r, l)) => {
            assert!(r <= ir && r <= or && l <= il && l <= ol);
            assert!(crate::wire::dp::bandwidth(r, l) <= max);
        }
        None => assert!(crate::wire::dp::bandwidth(1620, 1) > max),
    }
}

/// The DP capability rate and lane fields round trip through their
/// setters, whatever else the register holds.
#[kani::proof]
fn dp_capability_round_trips() {
    use crate::wire::config::DpCap;
    use crate::wire::dp::{cap_lanes, cap_rate, cap_set_lanes, cap_set_rate};
    const RATES: [u32; 4] = [1620, 2700, 5400, 8100];
    let raw: u32 = kani::any();
    let (ri, li): (usize, u32) = (kani::any(), kani::any());
    kani::assume(ri < 4 && li < 3);
    let c = cap_set_lanes(cap_set_rate(DpCap(raw), RATES[ri]), 1 << li);
    assert_eq!(cap_rate(c), RATES[ri]);
    assert_eq!(cap_lanes(c), 1 << li);
    assert_eq!(c.raw() & !(0x7f << 8), raw & !(0x7f << 8));
}

/// The allocation-mode granularity chosen for any bandwidth a DP link can
/// carry is one the adapter has, and the bandwidth fits its 8-bit fields.
#[kani::proof]
#[kani::unwind(5)]
fn dp_granularity_fits() {
    use crate::wire::dp::{granularity_code, granularity_for, round_up, to_units};
    let max: u32 = kani::any();
    kani::assume(max < 255_000);
    let g = granularity_for(max);
    assert!(granularity_code(g).is_some());
    assert!(max / g <= 255);
    assert!(to_units(max, g) <= 255);
    let r = round_up(max, g);
    assert!(r >= max && r - max < g && r % g == 0);
}

/// A link controller's per-port registers never leave configuration
/// space and never precede the capability.
#[kani::proof]
fn lc_offsets_are_bounded() {
    use crate::wire::config::{LcDesc, TB_LC_LINK_REQ};
    let cap: u16 = kani::any();
    kani::assume(cap <= 0x1fff);
    let desc = LcDesc(kani::any());
    let adapter: u8 = kani::any();
    if let Some(o) = crate::wire::lc::port_lc_offset(cap, desc, adapter) {
        assert!(u32::from(o) + u32::from(TB_LC_LINK_REQ) <= 0x1fff);
        assert!(o >= cap);
    }
}

/// Every router has a generation from 1 to 4; USB4 routers are 4 and only
/// they are.
#[kani::proof]
fn generations_are_total() {
    let (v, d, usb4): (u16, u16, bool) = (kani::any(), kani::any(), kani::any());
    let g = crate::wire::lc::generation(v, d, usb4);
    assert!((1..=4).contains(&g));
    assert_eq!(g == 4, usb4);
}

/// The grandmaster time is assembled from its three fields without
/// overlap (`tb_switch_tmu_post_time()`).
#[kani::proof]
fn tmu_local_time_composes() {
    let w: [u32; 3] = kani::any();
    let t = crate::tmu::local_time_ns(w);
    assert_eq!(t & 0xffff, u64::from(w[0] >> 16));
    assert_eq!((t >> 16) & 0xffff_ffff, u64::from(w[1]));
    assert_eq!(t >> 48, u64::from(w[2] & 0xffff));
}
