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

fn any_state() -> crate::wire::serdes::State {
    use crate::wire::serdes::State as S;
    let s: u8 = kani::any();
    kani::assume(s < 16);
    match s {
        0 => S::Unknown,
        1 => S::AnEnable,
        2 => S::RestartInit,
        3 => S::Restart,
        4 => S::DisableLinkOk,
        5 => S::AbilityDetectInit,
        6 => S::AbilityDetect,
        7 => S::AckDetectInit,
        8 => S::AckDetect,
        9 => S::CompleteAckInit,
        10 => S::CompleteAck,
        11 => S::IdleDetectInit,
        12 => S::IdleDetect,
        13 => S::LinkOk,
        14 => S::NextPageWaitInit,
        _ => S::NextPageWait,
    }
}

fn any_aneg() -> crate::wire::serdes::Aneg {
    crate::wire::serdes::Aneg {
        state: any_state(),
        flags: kani::any(),
        link_time: kani::any(),
        cur_time: kani::any(),
        ability_match_cfg: kani::any(),
        ability_match_count: kani::any(),
        ability_match: kani::any(),
        idle_match: kani::any(),
        ack_match: kani::any(),
        txconfig: kani::any(),
        rxconfig: kani::any(),
    }
}

/// `tg3_fiber_aneg_smachine()`, one tick from any state and any input:
/// it says done only from the two terminal states, a link it reports is
/// a complete negotiation, it never asks to send idles and words at once,
/// and an `ACK` first appears in our word only on entering ACK detection.
#[kani::proof]
#[kani::unwind(9)]
fn fiber_aneg_step_is_sound() {
    use crate::wire::serdes::{Out, Ret, State, cfg, mr};
    let mut a = any_aneg();
    let before = a;
    let rx: Option<u32> = if kani::any() { Some(kani::any()) } else { None };
    let fc: u16 = kani::any();
    let (ret, out) = a.step(rx, fc);
    if ret == Ret::Done {
        assert!(matches!(before.state, State::DisableLinkOk | State::LinkOk));
    }
    if a.state == State::LinkOk && ret == Ret::Done {
        assert!(a.flags & (mr::AN_COMPLETE | mr::LINK_OK) == mr::AN_COMPLETE | mr::LINK_OK);
    }
    if let Some(Out::Send(w)) = out {
        assert_eq!(w, a.txconfig);
        if w & cfg::ACK != 0 && before.txconfig & cfg::ACK == 0 {
            assert!(before.state == State::AckDetectInit);
        }
    }
    // The received word is what was read (or nothing on idles).
    assert_eq!(a.rxconfig, rx.unwrap_or(0));
    if !matches!(before.state, State::Unknown | State::AnEnable) {
        assert_eq!(a.ack_match, rx.is_some_and(|w| w & cfg::ACK != 0));
    }
}

/// The 1000BASE-X PAUSE resolution is the IEEE table applied to the same
/// bits at the copper positions, for every pair of advertisements.
#[kani::proof]
fn flowctrl_1000x_matches_ieee() {
    use crate::wire::serdes::resolve_flowctrl_1000x;
    let lcl: u16 = kani::any();
    let rmt: u16 = kani::any();
    let m = eth::mii::ADVERTISE_1000XPAUSE | eth::mii::ADVERTISE_1000XPSE_ASYM;
    let ieee = eth::pause::resolve_ieee((lcl & m) << 3, (rmt & m) << 3);
    assert_eq!(resolve_flowctrl_1000x(lcl, rmt), ieee);
}

/// A jumbo ring's extended BD carries the buffer's address, the jumbo
/// buffer size and flags, and a cookie naming its slot, in the standard
/// BD at offset 32 (the extra address list stays zero).
#[kani::proof]
fn jumbo_bd_cookie_names_the_slot() {
    use crate::wire::rx::{EXT_RXD_STD, RX_JMB_DMA_SZ, Ring, ext_std, flag, jumbo_bd};
    let addr: u64 = kani::any();
    let index: u16 = kani::any();
    let b = jumbo_bd(addr, index);
    let i: usize = kani::any();
    kani::assume(i < EXT_RXD_STD);
    assert_eq!(b[i], 0);
    let r = RetBd::decode(&ext_std(&b));
    assert_eq!(r.addr, addr);
    assert_eq!(r.idx_len, RX_JMB_DMA_SZ);
    assert_eq!(r.type_flags, flag::END | flag::JUMBO);
    assert_eq!(ring_of(r.opaque), Ring::Jumbo(index));
}

/// For every ASIC row and revision: the per-family columns this driver
/// added hang together. PCI-X exactly for the parts before the 5705 and
/// the 5780 class; the MBUF pools placed exactly before the 5705; 40-bit
/// DMA exactly on the 5780 class; `GRCMBOX` mailboxes exactly on the
/// 5906; the jumbo ring in use only on a jumbo-capable part outside the
/// 5780 class, with thresholds inside the BD cache.
#[kani::proof]
#[kani::unwind(24)]
fn chip_family_columns_consistent() {
    use crate::chip::{Asic, Class};
    use crate::ctrl::jumbo_ring;
    use crate::mac::rxbd_jumbo_thresholds;
    let i: usize = kani::any();
    kani::assume(i < ASICS.len());
    let low: u32 = kani::any();
    kani::assume(low < 0x1000);
    let row = &ASICS[i];
    let c = Chip::of(ChipRevId((row.asic.code() << 12) | low), info(row.asic));
    let pre = !c.has(Class::PLUS_5705);
    assert_eq!(c.info.pcix, pre || c.has(Class::CLASS_5780));
    assert_eq!(c.info.mbuf_pool.is_some(), pre);
    assert_eq!(c.info.dma_bits == 40, c.has(Class::CLASS_5780));
    assert_eq!(
        c.mailboxes() == crate::regs::Mailboxes::GRCMBOX,
        c.is(Asic::A5906)
    );
    let mtu: u32 = kani::any();
    kani::assume(mtu >= 60 && mtu <= c.max_mtu());
    if jumbo_ring(&c, mtu) {
        assert!(c.jumbo_capable && !c.has(Class::CLASS_5780));
        let pending: u32 = kani::any();
        kani::assume(pending >= 1 && pending < c.rings.jumbo);
        let Some((t, _)) = rxbd_jumbo_thresholds(&c, pending) else {
            panic!("a jumbo ring has thresholds");
        };
        assert!(t >= 1 && t <= 32);
    }
    if c.txd_mbox_hwbug || c.flush_writes {
        assert!(pre);
    }
}

/// The 5700 link polarity: always with `LED_CTRL_MODE_PHY_2`; otherwise a
/// BCM5411 at 100/1000 and anything else at 10.
#[kani::proof]
fn link_polarity_5700_matches_linux() {
    use crate::ctrl::link_polarity_5700;
    use eth::Speed;
    let led: u32 = kani::any();
    let id: u32 = kani::any();
    let s: u8 = kani::any();
    kani::assume(s < 4);
    let speed = match s {
        0 => None,
        1 => Some(Speed::M10),
        2 => Some(Speed::M100),
        _ => Some(Speed::M1000),
    };
    let p = link_polarity_5700(led, id, speed);
    let ten = speed == Some(Speed::M10);
    if led == crate::regs::led_ctrl::MODE_PHY_2 {
        assert!(p);
    } else if id & crate::phy::id::MASK == crate::phy::id::BCM5411 {
        assert_eq!(p, !ten);
    } else {
        assert_eq!(p, ten);
    }
}

/// Firmware TSO: IPv4 only, `TSO_BUG` (headers past 80 bytes of frame
/// refused), the MSS kept; the 5705 puts the option dwords in MSS bits
/// 15:11, the 5703/5704 in `base_flags` bits 15:12 (the BD's 16 bits).
#[kani::proof]
fn fw_tso_encodings() {
    let mss: u32 = kani::any();
    let hdr: u32 = kani::any();
    let ihl: u32 = kani::any();
    let opt: u32 = kani::any();
    let a5705: bool = kani::any();
    kani::assume(mss >= 1 && mss <= 0x7ff);
    kani::assume(hdr <= 0x3ff && ihl >= 5 && ihl <= 15 && opt <= 40);
    let t = Tso::Firmware { a5705 };
    assert!(tso_encode(t, mss, hdr, ihl, opt, true).is_err());
    let r = tso_encode(t, mss, hdr, ihl, opt, false);
    assert_eq!(r.is_err(), 14 + hdr > 80);
    if let Ok((f, m)) = r {
        assert!(f <= 0xffff && m <= 0xffff);
        let tsflags = (ihl - 5) + (opt >> 2);
        if a5705 {
            assert_eq!(m, mss | (tsflags << 11));
            assert_eq!(f >> 12, 0);
        } else {
            assert_eq!(m, mss);
            assert_eq!(f >> 12, tsflags & 0xf);
        }
    }
}

/// `tg3_request_firmware()`'s check and the scratch bound: an image is
/// accepted only if `len` covers the payload, and then every word it
/// writes lies inside the TX CPU's 16 KiB scratch.
#[kani::proof]
#[kani::unwind(18)]
fn fw_image_words_land_in_scratch() {
    use crate::wire::fw::{FwError, HDR_LEN, Header, Image, Need};
    let mut b = [0u8; HDR_LEN + 64];
    let h = Header {
        version: kani::any(),
        base_addr: kani::any(),
        len: kani::any(),
    }
    .encode();
    b[..HDR_LEN].copy_from_slice(&h);
    let n: usize = kani::any();
    kani::assume(n >= HDR_LEN && n <= b.len());
    let hdr = Header::decode(&b).unwrap();
    match Image::parse(&b[..n], Need::Tso) {
        Ok(img) => {
            assert!(hdr.len as usize >= n - HDR_LEN);
            assert_eq!(img.words() as usize, (n - HDR_LEN) / 4);
            let i: u32 = kani::any();
            kani::assume(i < img.words());
            assert!(img.word_offset(i) + 4 <= crate::regs::cpu::TX_SCRATCH_SIZE);
        }
        Err(FwError::BogusLength { len, data }) => {
            assert!(len < data);
            assert_eq!(data as usize, n - HDR_LEN);
        }
        Err(FwError::TooBig { need, have }) => assert!(need > have),
        Err(FwError::Short) => panic!("a whole header"),
    }
}

/// The 5705's MBUF pool starts after its firmware, on a 128-byte line,
/// is never empty and ends where Linux's does.
#[kani::proof]
fn mbuf_pool_5705_follows_the_firmware() {
    use crate::regs::sram;
    use crate::wire::fw::{MAX_FW_LEN_5705, mbuf_pool_5705};
    let len: u32 = kani::any();
    kani::assume(len <= MAX_FW_LEN_5705);
    let (addr, size) = mbuf_pool_5705(len);
    assert!(addr >= sram::MBUF_POOL_BASE5705 + len);
    assert_eq!(addr % 0x80, 0);
    assert!(size > 0);
    assert_eq!(
        addr + size + 0xa00,
        sram::MBUF_POOL_BASE5705 + sram::MBUF_POOL_SIZE5705
    );
}

/// `phy_resolve_aneg_linkmode()`: the result is a mode both sides
/// advertise, and no common mode is faster or (at the same speed) full
/// where it is half.
#[kani::proof]
fn phylib_resolution_is_the_best_common_mode() {
    use crate::phy::Advertise;
    use crate::wire::phylib::resolve;
    use eth::{Duplex, Speed};
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    kani::assume(a < 64 && b < 64);
    let common = a & b;
    let bit = |s: Speed, d: Duplex| -> u8 {
        let i = match s {
            Speed::M10 => 0,
            Speed::M100 => 2,
            _ => 4,
        };
        1 << (i + u8::from(d == Duplex::Full))
    };
    match resolve(Advertise(a), Advertise(b)) {
        None => assert_eq!(common, 0),
        Some((s, d)) => {
            let me = bit(s, d);
            assert_ne!(common & me, 0);
            // Every common mode ranks at or below it (bits are ordered
            // 10H, 10F, 100H, 100F, 1000H, 1000F).
            assert!(u32::from(common) < 2 * u32::from(me));
        }
    }
}

/// `tg3_mdio_init()`'s decisions are consistent for any PHY id: a FET is
/// on MII with auto power-down, an RGMII PHY is a BCM50610(M) or the
/// RTL8211, LED modes exist only for the PHYs `tg3_mdio_config_5785()`
/// names, and a Broadcom binding ignores the revision nibble.
#[kani::proof]
fn phylib_attach_consistent() {
    use crate::wire::phylib::{BrcmFlags, Driver, Interface, attach, id};
    let pid: u32 = kani::any();
    let d = Driver::bind(pid);
    let a = attach(d);
    if a.is_fet {
        assert!(a.interface == Interface::Mii);
        assert!(a.flags.contains(BrcmFlags::AUTO_PWRDWN_ENABLE));
    }
    if a.interface == Interface::Rgmii {
        assert!(matches!(
            d,
            Driver::Bcm50610 | Driver::Bcm50610M | Driver::Rtl8211
        ));
    }
    if a.led_modes.is_some() {
        assert!(matches!(
            d,
            Driver::Bcm50610 | Driver::Bcm50610M | Driver::BcmAc131 | Driver::Rtl8211
        ));
    }
    if d.is_bcm54xx() || d == Driver::BcmAc131 {
        let rev: u32 = kani::any();
        kani::assume(rev < 16);
        assert_eq!(Driver::bind((pid & id::MODEL_MASK) | rev), d);
    }
}

/// `tg3_adjust_link()`'s `MAC_MODE`: only the port mode and duplex bits
/// change; MII exactly for a 10/100 link (or an unknown speed on a 5785),
/// half duplex exactly for a half-duplex link.
#[kani::proof]
fn phylib_mac_mode_is_the_link() {
    use crate::regs::mac_mode;
    use crate::wire::phylib::{PhyStatus, adjust_mac_mode};
    use eth::{Duplex, Speed};
    let m: u32 = kani::any();
    let link: bool = kani::any();
    let s: u8 = kani::any();
    let half: bool = kani::any();
    let is_5785: bool = kani::any();
    kani::assume(s < 4);
    let speed = match s {
        0 => None,
        1 => Some(Speed::M10),
        2 => Some(Speed::M100),
        _ => Some(Speed::M1000),
    };
    let st = PhyStatus {
        link,
        speed,
        duplex: Some(if half { Duplex::Half } else { Duplex::Full }),
        rmt_pause: 0,
    };
    let r = adjust_mac_mode(m, &st, is_5785);
    let keep = !(mac_mode::PORT_MODE_MASK | mac_mode::HALF_DUPLEX);
    assert_eq!(r & keep, m & keep);
    let mii =
        link && (matches!(speed, Some(Speed::M10 | Speed::M100)) || (speed.is_none() && is_5785));
    let port = r & mac_mode::PORT_MODE_MASK;
    assert_eq!(port == mac_mode::PORT_MODE_MII, mii);
    if !mii {
        assert_eq!(port, mac_mode::PORT_MODE_GMII);
    }
    assert_eq!(r & mac_mode::HALF_DUPLEX != 0, link && half);
}

/// `tg3_mdio_config_5785()` on an MII PHY touches only the interface
/// timeout bits of `MAC_PHYCFG1` and writes the LED modes as given.
#[kani::proof]
fn phylib_config_5785_mii_keeps_other_bits() {
    use crate::regs::phycfg::*;
    use crate::wire::phylib::{Interface, Rgmii, config_5785};
    let led: u32 = kani::any();
    let c1: u32 = kani::any();
    let ext: u32 = kani::any();
    let c = config_5785(led, Interface::Mii, Rgmii::default(), c1, ext);
    let touched = CFG1_RGMII_INT | CFG1_RXCLK_TO_MASK | CFG1_TXCLK_TO_MASK;
    assert_eq!(c.phycfg1 & !touched, c1 & !touched);
    assert_eq!(c.phycfg1 & touched, CFG1_RXCLK_TIMEOUT | CFG1_TXCLK_TIMEOUT);
    assert_eq!(c.phycfg2, led);
    assert!(c.ext_rgmii.is_none());
}
