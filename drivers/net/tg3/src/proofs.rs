//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p tg3`. Each harness states a property over every
//! input of the given width (symbolic widths bounded before arithmetic),
//! so where the proptests sample, these exhaust.

use crate::chip::{ASICS, Chip, ChipRevId, Tso, info};
use crate::mac::{Bus, rxbd_thresholds};
use crate::phy::{aux_stat_speed_duplex, compose_id};
use crate::ring::{advance, distance, handle_done, pending, released};
use crate::wire::nvram::{self as wn, NvramInfo, jedec};
use crate::wire::rx::{RetBd, RxVerdict, err, ring_of, std_bd, verdict};
use crate::wire::stats::{add32, add32_linux};
use crate::wire::status::Status;
use crate::wire::tx::{TxBd, split_count, split_len, tso_encode, tso3_hdr_len};

fn any_ring() -> (u32, u32, u32) {
    let shift: u32 = kani::any();
    kani::assume(shift >= 1 && shift <= 12);
    let size = 1u32 << shift;
    let head: u32 = kani::any();
    let tail: u32 = kani::any();
    kani::assume(head < size && tail < size);
    (size, head, tail)
}

/// `advance` accepts exactly the indices in `head..=tail` and releases the
/// distance to them; the released count never exceeds what was in flight.
#[kani::proof]
fn ring_advance_accepts_the_window() {
    let (size, head, tail) = any_ring();
    let new: u32 = kani::any();
    kani::assume(new < size);
    let in_flight = distance(size, head, tail);
    match advance(size, head, tail, new) {
        Some(k) => {
            assert!(k <= in_flight);
            assert_eq!((head + k) % size, new);
        }
        None => {
            // Not reachable from head within the window.
            assert!(distance(size, head, new) > in_flight);
        }
    }
    // Out-of-range indices are refused.
    assert!(advance(size, head, tail, size).is_none());
}

/// `released` is "not in `head..tail`", and the tail itself is released.
#[kani::proof]
fn ring_released_is_outside_the_window() {
    let (size, head, tail) = any_ring();
    let s: u32 = kani::any();
    kani::assume(s < size);
    let inside = distance(size, head, s) < distance(size, head, tail);
    assert_eq!(released(size, head, tail, s), !inside);
    assert!(released(size, head, tail, tail));
}

/// A frame whose BDs are all in flight is not done; once the consumer
/// passes its last BD it is.
#[kani::proof]
fn ring_handle_done_tracks_the_last_bd() {
    let (size, head, tail) = any_ring();
    let count: u32 = kani::any();
    let in_flight = distance(size, head, tail);
    kani::assume(count >= 1 && count <= in_flight);
    // The oldest frame starts at head.
    assert!(!handle_done(size, head, tail, head, count));
    // After the consumer moves past it, it is done.
    let new_head = (head + count) % size;
    assert!(handle_done(size, new_head, tail, head, count));
}

/// The return ring's pending count is the distance, and never reaches the size.
#[kani::proof]
fn ring_pending_bounded() {
    let (size, cons, prod) = any_ring();
    let p = pending(size, cons, prod);
    assert!(p < size);
    assert_eq!((cons + p) % size, prod);
}

/// Every send BD decodes to what was encoded.
#[kani::proof]
fn tx_bd_roundtrip() {
    let bd = TxBd {
        addr: kani::any(),
        len: kani::any(),
        flags: kani::any(),
        mss: kani::any(),
        vlan: kani::any(),
    };
    assert_eq!(TxBd::decode(&bd.encode()), bd);
}

/// `tg3_tx_frag_set()`'s split covers the segment, keeps every chunk
/// within the limit and above 8 bytes.
#[kani::proof]
#[kani::unwind(36)]
fn tx_split_covers_the_segment() {
    let len: u32 = kani::any();
    let which: u8 = kani::any();
    let limit = if which & 1 == 0 { 2048 } else { 4096 };
    kani::assume(len > 8 && len <= 0xffff);
    let n = split_count(len, limit);
    assert!(n >= 1 && n <= 33);
    let i: u32 = kani::any();
    kani::assume(i < n);
    let c = split_len(len, limit, i);
    assert!(c > 8 && c <= limit);
    assert_eq!(split_len(len, limit, n), 0);
}

/// The split's chunks sum to the segment (bounded to segments of a few chunks).
#[kani::proof]
#[kani::unwind(8)]
fn tx_split_sums() {
    let len: u32 = kani::any();
    kani::assume(len > 8 && len <= 4 * 2048 + 2047);
    let n = split_count(len, 2048);
    let mut sum = 0;
    let mut i = 0;
    while i < n {
        sum += split_len(len, 2048, i);
        i += 1;
    }
    assert_eq!(sum, len);
}

/// `HW_TSO_3`'s header length survives the BD, the MSS keeps its 14 bits,
/// and the flags fit the BD's 16.
#[kani::proof]
fn tso3_header_length_roundtrip() {
    let mss: u32 = kani::any();
    let hdr: u32 = kani::any();
    kani::assume(mss >= 1 && mss <= 0x3fff);
    kani::assume(hdr <= 0x3ff && hdr % 4 == 0);
    let (f, m) = tso_encode(Tso::Hw3, mss, hdr, 5, 0, false).unwrap();
    assert!(f <= 0xffff && m <= 0xffff);
    assert_eq!(m & 0x3fff, mss);
    assert_eq!(tso3_hdr_len(f as u16, m as u16), hdr);
}

/// `HW_TSO_1`/`HW_TSO_2` keep the MSS in the low bits; the TSO bug
/// refuses exactly IPv4 headers past 80 bytes of frame.
#[kani::proof]
fn tso12_encodings() {
    let mss: u32 = kani::any();
    let hdr: u32 = kani::any();
    let ihl: u32 = kani::any();
    let opt: u32 = kani::any();
    kani::assume(mss >= 1 && mss <= 0x1ff);
    kani::assume(hdr <= 0x3ff && ihl >= 5 && ihl <= 15 && opt <= 40);
    let (_, m) = tso_encode(Tso::Hw2, mss, hdr, ihl, opt, false).unwrap();
    assert_eq!(m & 0x1ff, mss);
    let r = tso_encode(Tso::Hw1 { bug: true }, mss, hdr, ihl, opt, false);
    assert_eq!(r.is_err(), 14 + hdr > 80);
    if let Ok((_, m)) = tso_encode(Tso::Hw1 { bug: false }, mss, hdr, ihl, opt, false) {
        assert_eq!(m & 0x7ff, mss);
    }
}

/// Every return BD decodes to what was encoded; a delivered frame never
/// reports more bytes than the BD and is never errored.
#[kani::proof]
fn rx_bd_roundtrip_and_verdict() {
    let bd = RetBd {
        addr: kani::any(),
        idx_len: kani::any(),
        type_flags: kani::any(),
        ip_tcp_csum: kani::any(),
        err_vlan: kani::any(),
        opaque: kani::any(),
    };
    assert_eq!(RetBd::decode(&bd.encode()), bd);
    match verdict(&bd) {
        RxVerdict::Deliver { len, .. } => {
            assert_eq!(bd.err_vlan & err::MASK, 0);
            assert!(u32::from(len) <= bd.idx_len & 0xffff);
        }
        RxVerdict::Drop { errors } => assert!(errors != 0),
    }
}

/// The BD the host posts carries its slot back in the cookie.
#[kani::proof]
fn std_bd_cookie_names_the_slot() {
    let addr: u64 = kani::any();
    let idx: u16 = kani::any();
    let b = RetBd::decode(&std_bd(addr, 1536, idx));
    assert_eq!(b.addr, addr);
    assert_eq!(ring_of(b.opaque), crate::wire::rx::Ring::Std(idx));
}

/// Every status block decodes to what was encoded.
#[kani::proof]
fn status_roundtrip() {
    let s = Status {
        status: kani::any(),
        tag: kani::any(),
        rx_std_consumer: kani::any(),
        rx_producer: kani::any(),
        tx_consumer: kani::any(),
    };
    assert_eq!(Status::decode(&s.encode()), s);
}

/// `TG3_STAT_ADD32`'s two-word carry is 64-bit wrapping addition.
#[kani::proof]
fn stat_add32_is_the_linux_pair() {
    let high: u32 = kani::any();
    let low: u32 = kani::any();
    let v: u32 = kani::any();
    let (h, l) = add32_linux(high, low, v);
    let total = (u64::from(high) << 32) | u64::from(low);
    assert_eq!(add32(total, v), (u64::from(h) << 32) | u64::from(l));
}

/// `tg3_nvram_logical_addr()` inverts `tg3_nvram_phys_addr()` for the
/// AT45DB0x1B's 264-byte pages, and a page offset stays below the page.
/// (Linux uses the same 9-bit page position for 528-byte pages, whose
/// offsets need 10 bits; that translation is kept as Linux has it and is
/// not invertible.)
#[kani::proof]
fn nvram_translation_inverts() {
    let addr: u32 = kani::any();
    kani::assume(addr < 0x40_0000);
    let i = NvramInfo {
        jedec: jedec::ATMEL,
        pagesize: 264,
        buffered: true,
        flash: true,
        ..NvramInfo::default()
    };
    let p = i.phys_addr(addr);
    assert!(p & 0x1ff < i.pagesize);
    assert_eq!(i.logical_addr(p), addr);
}

/// The MAC address register words round-trip.
#[kani::proof]
fn mac_words_roundtrip() {
    let a: [u8; 6] = kani::any();
    let (h, l) = wn::mac_words(&a);
    assert_eq!(wn::mac_from_regs(h, l), a);
    assert_eq!(wn::mac_from_mailbox(h | (0x484b << 16), l), Some(a));
    assert!(wn::backoff_seed(&a) <= 0x3ff);
}

/// `tg3_phy_probe()`'s composition of the PHY id is injective.
#[kani::proof]
fn phy_id_composition_injective() {
    let a: u16 = kani::any();
    let b: u16 = kani::any();
    let c: u16 = kani::any();
    let d: u16 = kani::any();
    kani::assume((a, b) != (c, d));
    assert_ne!(compose_id(a, b), compose_id(c, d));
}

/// Every `AUX_STAT` value either names a speed and duplex or none; a
/// FET always names one.
#[kani::proof]
fn aux_stat_total() {
    let v: u16 = kani::any();
    assert!(aux_stat_speed_duplex(v, true).is_some());
    let known = matches!(
        v & 0x0700,
        0x0100 | 0x0200 | 0x0300 | 0x0500 | 0x0600 | 0x0700
    );
    assert_eq!(aux_stat_speed_duplex(v, false).is_some(), known);
}

/// For every ASIC and every revision of it, the resolution is consistent:
/// the standard ring holds `rx_std_max_post`, the return ring is at least
/// the standard ring's in-flight maximum, jumbo BD flags imply jumbo
/// capability, and the BD replenish threshold is positive and within the
/// BD cache.
#[kani::proof]
#[kani::unwind(24)]
fn chip_resolution_consistent() {
    let i: usize = kani::any();
    kani::assume(i < ASICS.len());
    let low: u32 = kani::any();
    kani::assume(low < 0x1000);
    let row = &ASICS[i];
    let rev = ChipRevId((row.asic.code() << 12) | low);
    let c = Chip::of(rev, info(row.asic));
    assert!(c.rx_std_max_post() <= c.rings.std);
    assert!(c.rings.ret >= c.rings.std / 4);
    assert!(c.rings.std.is_power_of_two() && c.rings.ret.is_power_of_two());
    if c.jumbo_bdflag {
        assert!(c.jumbo_capable);
    }
    let pending: u32 = kani::any();
    kani::assume(pending >= 1 && pending < c.rings.std);
    let (t, _) = rxbd_thresholds(&c, pending);
    assert!(t >= 1 && t <= c.info.std_bdcache / 2);
    let _ = Bus::default();
}
