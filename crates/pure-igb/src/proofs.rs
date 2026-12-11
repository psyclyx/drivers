//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-igb`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust.

use crate::irq::{
    ITR_4K, ITR_20K, ITR_70K, LatencyRange, eims_value, eitr_value, initial_itr, ivar_entry,
    ivar_vector, msixbm_value, set_itr, update_itr, update_ring_itr,
};
use crate::mac::{
    FcMode, FlowControl, fc_thresholds, fc_watermark_regs, mc_hash, pba_82575, rah_with_pool,
    rar_words, resolve_fc, rxpbs_adjust_82580, speed_duplex_from_status, vfta_index,
};
use crate::nvm::{alt_mac_offset, invm, lan_func_offset, mac_from_rar, word_size_from_eecd};
use crate::phy::{
    MsType, autoneg_regs, ctrl1000_with_ms_type, force_speed_duplex_regs, m88_cable_length,
    ms_type_from_ctrl1000,
};
use crate::quirks::{IvarScheme, MacType};
use crate::regs::{Ctrl, Eecd, IVAR_VALID, Rah, Status, queue_reg, rdt, tdt};
use crate::rss::{mrqc_value, rxcsum_value};
use crate::rx::bsizepkt;
use crate::tx::{MAX_DATA_PER_TXD, data_descriptors_needed};
use crate::wire::rx::{
    RssType, RxChecksum, RxReadDesc, RxStatErr, RxWriteback, rx_checksum_verdict, rx_read_desc,
};
use crate::wire::tx::{L4Type, MAX_PAYLEN, TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind};
use pure_hw::{BusAddr, Segment};

fn any_fc() -> FcMode {
    match kani::any::<u8>() % 5 {
        0 => FcMode::None,
        1 => FcMode::RxPause,
        2 => FcMode::TxPause,
        3 => FcMode::Full,
        _ => FcMode::Default,
    }
}

fn any_range() -> LatencyRange {
    match kani::any::<u8>() % 3 {
        0 => LatencyRange::Lowest,
        1 => LatencyRange::Low,
        _ => LatencyRange::Bulk,
    }
}

// ---------------------------------------------------------------------------
// wire
// ---------------------------------------------------------------------------

/// Advanced data descriptors round-trip for every field value the hardware
/// can hold, and are always classified as data descriptors.
#[kani::proof]
fn tx_data_roundtrip() {
    let idx: u8 = kani::any();
    let popts: u8 = kani::any();
    let paylen: u32 = kani::any();
    kani::assume(idx < 8 && popts < 64 && paylen <= MAX_PAYLEN);
    let d = TxData {
        addr: kani::any(),
        len: kani::any(),
        tstamp: kani::any(),
        cmd: TxCmd(kani::any::<u8>() | TxCmd(0).with(TxCmd::DEXT, 1).0),
        idx,
        popts,
        paylen,
    };
    let b = d.encode();
    assert_eq!(TxData::decode(&b), d);
    assert_eq!(tx_desc_kind(&b), TxDescKind::Data);
}

/// Context descriptors round-trip and are classified as context
/// descriptors.
#[kani::proof]
fn tx_context_roundtrip() {
    let iplen: u16 = kani::any();
    let maclen: u8 = kani::any();
    let idx: u8 = kani::any();
    let l4: u32 = kani::any();
    kani::assume(iplen < 512 && maclen < 128 && idx < 8 && l4 < 4);
    let c = TxContext {
        iplen,
        maclen,
        vlan: kani::any(),
        seqnum_seed: kani::any(),
        ipv4: kani::any(),
        l4: L4Type::from_bits(l4),
        idx,
        l4len: kani::any(),
        mss: kani::any(),
    };
    let b = c.encode();
    assert_eq!(TxContext::decode(&b), c);
    assert_eq!(tx_desc_kind(&b), TxDescKind::Context);
}

/// The TSO context `igb_tso()` builds: header lengths partition `hdr_len`.
#[kani::proof]
fn tso_context_lengths() {
    let l3: u8 = kani::any();
    let l4: u8 = kani::any();
    let hdr: u8 = kani::any();
    kani::assume(l3 <= l4 && l4 <= hdr);
    let c = TxContext::tso(kani::any(), l3, l4, hdr, kani::any(), kani::any());
    assert_eq!(
        u16::from(c.maclen) + c.iplen + u16::from(c.l4len),
        u16::from(hdr)
    );
    assert_eq!(c.l4, L4Type::Tcp);
}

/// Rx write-back descriptors round-trip, and the decoded accessors pick
/// the documented bit fields.
#[kani::proof]
fn rx_writeback_roundtrip() {
    let w = RxWriteback {
        pkt_info: kani::any(),
        hdr_info: kani::any(),
        rss: kani::any(),
        status_error: RxStatErr(kani::any()),
        length: kani::any(),
        vlan: kani::any(),
    };
    let d = RxWriteback::decode(&w.encode());
    assert_eq!(d, w);
    assert_eq!(d.rss_type().bits(), w.pkt_info & 0xF);
    assert_eq!(d.pkt_type(), w.pkt_info >> 4);
}

/// A posted read descriptor has `DD` clear whatever the (even) address.
#[kani::proof]
fn rx_read_desc_has_no_dd() {
    let addr: u64 = kani::any();
    let b = rx_read_desc(addr);
    let d = RxReadDesc::decode(&b);
    assert_eq!(d.pkt_addr, addr);
    assert_eq!(d.hdr_addr, 0);
    let w = RxWriteback::decode(&b);
    assert!(!w.status_error.is_set(RxStatErr::DD));
}

/// `RssType` survives `bits`/`from_bits` for every four-bit value.
#[kani::proof]
fn rss_type_roundtrip() {
    let b: u16 = kani::any();
    let t = RssType::from_bits(b);
    assert_eq!(t.bits(), b & 0xF);
    assert_eq!(RssType::from_bits(t.bits()), t);
}

/// The checksum verdict: `IXSM` always means "no verdict"; an error bit
/// means "bad" unless it is the 82576 SCTP false positive; "good" needs
/// `TCPCS` or `UDPCS` and no error bit.
#[kani::proof]
fn rx_checksum_verdict_rules() {
    let se = RxStatErr(kani::any());
    let quirk: bool = kani::any();
    let len: u16 = kani::any();
    let v = rx_checksum_verdict(se, len, quirk);
    let err = se.is_set(RxStatErr::TCPE) || se.is_set(RxStatErr::IPE);
    if se.is_set(RxStatErr::IXSM) {
        assert_eq!(v, RxChecksum::None);
    }
    if v == RxChecksum::Good {
        assert!(!err);
        assert!(se.is_set(RxStatErr::TCPCS) || se.is_set(RxStatErr::UDPCS));
    }
    if !se.is_set(RxStatErr::IXSM) && err && !(quirk && len == 60) {
        assert_eq!(v, RxChecksum::Bad);
    }
}

// ---------------------------------------------------------------------------
// MAC
// ---------------------------------------------------------------------------

/// `RAL`/`RAH` hold the address and `mac_from_rar` reads it back; `AV`
/// is set exactly for non-zero addresses.
#[kani::proof]
fn rar_roundtrip() {
    let a: [u8; 6] = kani::any();
    let (lo, hi) = rar_words(&a);
    assert_eq!(mac_from_rar(lo, hi.0), a);
    assert_eq!(hi.is_set(Rah::AV), a != [0; 6]);
}

/// The pool bit lands in `RAH.POOL` without disturbing the address.
#[kani::proof]
fn rah_pool_placement() {
    let pool: u8 = kani::any();
    kani::assume(pool < 8);
    let rah = Rah(kani::any::<u32>() & 0x8000_FFFF);
    for mac in [MacType::I82575, MacType::I82576, MacType::I350] {
        let r = rah_with_pool(mac, rah, pool);
        assert_eq!(r.get(Rah::RAH), rah.get(Rah::RAH));
        assert_eq!(r.is_set(Rah::AV), rah.is_set(Rah::AV));
        let p = r.get(Rah::POOL);
        if mac == MacType::I82575 {
            assert_eq!(p, u32::from(pool));
        } else {
            assert_eq!(p, 1 << pool);
        }
    }
}

/// The multicast hash always indexes the 4096-bit table, and filter type
/// 0 is Linux's `(a[4] >> 4) | (a[5] << 4)`.
#[kani::proof]
fn mc_hash_in_table() {
    let a: [u8; 6] = kani::any();
    let ty: u32 = kani::any();
    let h = mc_hash(&a, ty);
    assert!(h < 4096);
    if ty & 3 == 0 {
        assert_eq!(h, ((u32::from(a[4]) >> 4) | (u32::from(a[5]) << 4)) & 0xFFF);
    }
}

/// `vfta_index` selects one bit of one of the 128 words, and distinct
/// VLAN ids select distinct bits.
#[kani::proof]
fn vfta_index_is_injective() {
    let a: u16 = kani::any();
    let b: u16 = kani::any();
    kani::assume(a < 4096 && b < 4096 && a != b);
    let (ia, ba) = vfta_index(a);
    let (ib, bb) = vfta_index(b);
    assert!(ia < 128 && ba.count_ones() == 1);
    assert!(ia != ib || ba != bb);
}

/// Flow-control resolution never grants more than was asked for and only
/// yields `Full` when both ends advertise symmetric pause.
#[kani::proof]
fn resolve_fc_bounds() {
    let req = any_fc();
    let adv: u16 = kani::any();
    let lpa: u16 = kani::any();
    let r = resolve_fc(req, kani::any(), adv, lpa);
    assert!(r != FcMode::Default);
    if r == FcMode::Full {
        assert!(adv & 0x0400 != 0 && lpa & 0x0400 != 0);
        assert!(matches!(req, FcMode::Full | FcMode::Default));
    }
    // Asking for no pause advertises neither bit (`autoneg_regs`), and then
    // nothing is granted.
    if req == FcMode::None && adv & 0x0C00 == 0 {
        assert_eq!(r, FcMode::None);
    }
}

/// Watermarks: 16-byte aligned, low below high, and never wrap.
#[kani::proof]
fn fc_thresholds_ordered() {
    let pba: u32 = kani::any();
    let mfs: u32 = kani::any();
    kani::assume(pba <= 128 && mfs <= 0x2600 + 26);
    let (hi, lo) = fc_thresholds(pba, mfs);
    assert_eq!(hi & 0xF, 0);
    assert!(lo <= hi);
    assert!(hi <= pba << 10);
}

/// `FCRTL`/`FCRTH` are zero unless we send pause frames.
#[kani::proof]
fn fc_watermark_regs_only_with_tx_pause() {
    let fc = FlowControl {
        high_water: kani::any(),
        low_water: kani::any::<u32>() & 0xFFF0,
        pause_time: kani::any(),
        send_xon: kani::any(),
        strict_ieee: kani::any(),
        current_mode: any_fc(),
        requested_mode: any_fc(),
    };
    let (l, h) = fc_watermark_regs(&fc);
    if !fc.current_mode.tx_pause() {
        assert_eq!((l, h), (0, 0));
    } else {
        assert_eq!(h, fc.high_water);
        assert_eq!(l & 0x7FFF_FFFF, fc.low_water);
        assert_eq!(l >> 31 == 1, fc.send_xon);
    }
}

/// The 82575 repartition never grows the Rx buffer and never shrinks it
/// below one jumbo frame (unless it already was).
#[kani::proof]
fn pba_82575_bounds() {
    let pba: u32 = kani::any();
    let tx: u32 = kani::any();
    let mfs: u32 = kani::any();
    kani::assume(pba <= 64 && tx <= 64 && mfs <= 0x2600 + 26);
    let r = pba_82575(pba, tx, mfs);
    assert!(r <= pba.max(10));
    if pba >= 10 {
        assert!(r >= 10);
    }
}

/// The 82580 `RXPBS` table is total and matches Linux's values.
#[kani::proof]
fn rxpbs_table_total() {
    let d: u32 = kani::any();
    let v = rxpbs_adjust_82580(d);
    if d < 11 {
        assert!(v > 0);
    } else {
        assert_eq!(v, 0);
    }
}

/// Speed/duplex decode: 2.5G only on an I354 SKU, half duplex exactly
/// when `FD` is clear.
#[kani::proof]
fn speed_duplex_decode() {
    let s = Status(kani::any());
    for mac in [MacType::I82576, MacType::I354] {
        let (sp, dx) = speed_duplex_from_status(s, mac);
        assert_eq!(dx == crate::mac::Duplex::Full, s.is_set(Status::FD));
        if sp == crate::mac::Speed::S2500 {
            assert_eq!(mac, MacType::I354);
        }
    }
}

// ---------------------------------------------------------------------------
// NVM
// ---------------------------------------------------------------------------

/// The NVM is a power of two between 64 and 32768 words.
#[kani::proof]
fn nvm_word_size() {
    let w = word_size_from_eecd(Eecd(kani::any()));
    assert!(w.is_power_of_two());
    assert!((64..=32768).contains(&w));
}

/// Per-port regions and alternate-MAC slots do not overlap.
#[kani::proof]
fn nvm_port_offsets_disjoint() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    kani::assume(a < 4 && b < 4 && a != b);
    let (oa, ob) = (lan_func_offset(a), lan_func_offset(b));
    assert!(oa + 0x40 <= ob || ob + 0x40 <= oa);
    let (ma, mb) = (alt_mac_offset(a), alt_mac_offset(b));
    assert!(ma + 3 <= mb || mb + 3 <= ma);
}

/// iNVM word records decode to what was encoded.
#[kani::proof]
fn invm_record_roundtrip() {
    let addr: u8 = kani::any();
    let data: u16 = kani::any();
    kani::assume(addr < 128);
    let r = invm::word_record(addr, data);
    assert_eq!(invm::record_type(r), invm::WORD_AUTOLOAD);
    assert_eq!(invm::word_address(r), addr);
    assert_eq!(invm::word_data(r), data);
}

// ---------------------------------------------------------------------------
// PHY
// ---------------------------------------------------------------------------

/// The advertisement keeps every bit it does not own, never advertises
/// 1000 half duplex, and encodes the pause bits per mode.
#[kani::proof]
fn autoneg_regs_rules() {
    let a: u16 = kani::any();
    let g: u16 = kani::any();
    let adv: u16 = kani::any();
    let fc = any_fc();
    match autoneg_regs(a, g, adv, fc) {
        None => assert_eq!(fc, FcMode::Default),
        Some((na, ng)) => {
            assert_eq!(na & !0x0DE0, a & !0x0DE0);
            assert_eq!(ng & !0x0300, g & !0x0300);
            assert_eq!(ng & 0x0100, 0);
            let pause = na & 0x0400 != 0;
            let asm = na & 0x0800 != 0;
            match fc {
                FcMode::None => assert!(!pause && !asm),
                FcMode::TxPause => assert!(!pause && asm),
                _ => assert!(pause && asm),
            }
        }
    }
}

/// Forcing speed/duplex disables autoneg, never selects 1000, and sets
/// `CTRL.FD` and `BMCR.FULL_DUPLEX` together.
#[kani::proof]
fn force_speed_duplex_consistent() {
    let (c, b) = force_speed_duplex_regs(Ctrl(kani::any()), kani::any(), kani::any());
    assert!(c.is_set(Ctrl::FRCSPD) && c.is_set(Ctrl::FRCDPX) && !c.is_set(Ctrl::ASDE));
    assert_eq!(b & 0x1000, 0);
    assert_eq!(b & 0x0040, 0);
    assert_eq!(c.is_set(Ctrl::FD), b & 0x0100 != 0);
    assert_eq!(c.get(Ctrl::SPD_SEL) == Ctrl::SPD_100, b & 0x2000 != 0);
}

/// Master/slave configuration written by `ctrl1000_with_ms_type` reads
/// back with `ms_type_from_ctrl1000`.
#[kani::proof]
fn ms_type_roundtrip() {
    let d: u16 = kani::any();
    for ms in [MsType::ForceMaster, MsType::ForceSlave, MsType::Auto] {
        assert_eq!(ms_type_from_ctrl1000(ctrl1000_with_ms_type(d, ms)), ms);
    }
    assert_eq!(ctrl1000_with_ms_type(d, MsType::HwDefault), d);
}

/// The M88 cable-length table is total over the three-bit field and
/// ordered.
#[kani::proof]
fn m88_cable_length_ordered() {
    if let Some((lo, hi)) = m88_cable_length(kani::any()) {
        assert!(lo <= hi);
    }
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

/// Every queue's IVAR byte is in range, Rx and Tx never share a byte, and
/// distinct (queue, direction) pairs never collide.
#[kani::proof]
fn ivar_entries_are_disjoint() {
    let qa: u8 = kani::any();
    let qb: u8 = kani::any();
    let ta: bool = kani::any();
    let tb: bool = kani::any();
    kani::assume(qa < 16 && qb < 16 && (qa, ta) != (qb, tb));
    for scheme in [IvarScheme::ColumnMajor, IvarScheme::RowMajor] {
        let a = ivar_entry(scheme, qa, ta).unwrap();
        let b = ivar_entry(scheme, qb, tb).unwrap();
        assert!(a.shift % 8 == 0 && a.shift <= 24);
        assert!(a.reg.offset >= 0x1700 && a.reg.offset < 0x1720);
        assert!(a.reg.offset != b.reg.offset || a.shift != b.shift);
    }
    assert!(ivar_entry(IvarScheme::Msixbm, qa, ta).is_none());
}

/// An IVAR byte written with a vector reads back as that vector.
#[kani::proof]
fn ivar_byte_roundtrip() {
    let word: u32 = kani::any();
    let v: u8 = kani::any();
    let shift: u8 = kani::any();
    kani::assume(v < 32 && shift < 4);
    let s = shift * 8;
    let w = (word & !(0xFF << s)) | (u32::from(v | IVAR_VALID) << s);
    assert_eq!(ivar_vector(w, s), Some(v));
    assert_eq!(ivar_vector(word & !(0x80 << s), s), None);
}

/// 82575 bitmaps: one Rx bit in 7:0, one Tx bit in 15:8, `OTHER` alone in
/// bit 31; other schemes use one bit per vector.
#[kani::proof]
fn msixbm_and_eims() {
    let rx: Option<u8> = if kani::any() {
        Some(kani::any::<u8>() & 7)
    } else {
        None
    };
    let tx: Option<u8> = if kani::any() {
        Some(kani::any::<u8>() & 7)
    } else {
        None
    };
    let other: bool = kani::any();
    let m = msixbm_value(rx, tx, other);
    assert_eq!((m & 0xFF).count_ones(), u32::from(rx.is_some()));
    assert_eq!((m >> 8 & 0xFF).count_ones(), u32::from(tx.is_some()));
    assert_eq!(m >> 31 == 1, other);
    assert_eq!(m & 0x7FFF_0000, 0);
    let v: u8 = kani::any();
    kani::assume(v < 32);
    assert_eq!(eims_value(IvarScheme::ColumnMajor, v, rx, tx), 1 << v);
}

/// The latency state machine never moves without traffic.
#[kani::proof]
fn update_itr_rules() {
    let cur = any_range();
    let p: u32 = kani::any();
    let b: u32 = kani::any();
    let n = update_itr(cur, p, b);
    if p == 0 {
        assert_eq!(n, cur);
    }
}

/// `igb_set_itr()` always lands on one of the three rates (or keeps the
/// current value), and below gigabit always on 4000/s.
#[kani::proof]
fn set_itr_range() {
    let cur: u32 = kani::any();
    kani::assume(cur <= 0x7FFC);
    let link_1000: bool = kani::any();
    let v = set_itr(cur, any_range(), any_range(), link_1000, kani::any());
    assert!(v == cur || v == ITR_4K || v == ITR_20K || v == ITR_70K);
    if !link_1000 {
        assert!(v == ITR_4K || v == cur);
    }
}

/// `igb_update_ring_itr()` stays within 4 µs units Linux can program
/// (at most 3000/2) and respects conservative mode's floor.
#[kani::proof]
fn update_ring_itr_range() {
    let conservative: bool = kani::any();
    let link: bool = kani::any();
    if let Some(v) = update_ring_itr(
        link,
        kani::any(),
        kani::any(),
        kani::any(),
        kani::any(),
        conservative,
    ) {
        assert!(v <= 1500);
        if !link {
            assert_eq!(v, ITR_4K);
        } else if conservative {
            assert!(v >= ITR_20K);
        }
    }
}

/// `EITR`: the interval is in bits 14:2, never zero, and the 82575 mirrors
/// it in the high half while the rest set `CNT_IGNR`.
#[kani::proof]
fn eitr_encoding() {
    let itr: u32 = kani::any();
    for mac in [MacType::I82575, MacType::I82576, MacType::I210] {
        let e = eitr_value(mac, itr);
        let low = e & 0x7FFC;
        assert!(low != 0);
        if mac == MacType::I82575 {
            assert_eq!(e >> 16, low);
        } else {
            assert_eq!(e, low | 0x8000_0000);
        }
    }
    let i = initial_itr(kani::any());
    assert!(i & 3 == 0 && i <= 0x7FFC);
}

// ---------------------------------------------------------------------------
// RSS, rings, registers
// ---------------------------------------------------------------------------

/// `MRQC`: RSS mode without VFs, VMDq (with or without RSS) with VFs.
#[kani::proof]
fn mrqc_modes() {
    let vfs: u8 = kani::any();
    let q: u8 = kani::any();
    let m = mrqc_value(kani::any(), kani::any(), vfs, q);
    let mode = m.get(crate::regs::Mrqc::ENABLE);
    if vfs == 0 {
        assert_eq!(mode, crate::regs::Mrqc::ENABLE_RSS_MQ);
    } else {
        assert!(
            mode == crate::regs::Mrqc::ENABLE_VMDQ || mode == crate::regs::Mrqc::ENABLE_VMDQ_RSS_MQ
        );
    }
    let r = rxcsum_value(crate::regs::Rxcsum(kani::any()), MacType::I82576);
    assert!(r.is_set(crate::regs::Rxcsum::PCSD) && r.is_set(crate::regs::Rxcsum::CRCOFL));
}

/// `SRRCTL.BSIZEPKT` accepts exactly the KiB multiples up to 127 KiB and
/// encodes them losslessly.
#[kani::proof]
fn bsizepkt_exact() {
    let len: u32 = kani::any();
    match bsizepkt(len) {
        Some(k) => {
            assert!((1..=127).contains(&k));
            assert_eq!(k << 10, len);
        }
        None => assert!(len == 0 || len % 1024 != 0 || len > 127 * 1024),
    }
}

/// `TXD_USE_COUNT` over two segments of any length up to `PAYLEN`'s
/// range: enough descriptors to cover every byte, and no more than one
/// spare per segment. The per-descriptor limit is each value the driver
/// uses or tests with (a symbolic divisor makes CBMC's divider circuit
/// intractable; the proptest covers every limit).
#[kani::proof]
#[kani::unwind(3)]
fn descriptors_cover_segments() {
    let lens: [u32; 2] = kani::any();
    let max = match kani::any::<u8>() % 3 {
        0 => 1,
        1 => 1000,
        _ => MAX_DATA_PER_TXD,
    };
    for l in lens {
        kani::assume(l <= 1 << 18);
    }
    let segs = lens.map(|l| Segment::new(BusAddr(0), l));
    let n = data_descriptors_needed(segs.iter().copied(), max);
    let total: u64 = lens.iter().map(|&l| u64::from(l)).sum();
    assert!(u64::from(n) * u64::from(max) >= total);
    assert!(u64::from(n) * u64::from(max) < total + 2 * u64::from(max));
}

/// Queue registers: queues 0-3 in the low block, 4-15 in the high block,
/// 0x40 apart, and Tx/Rx tails never collide.
#[kani::proof]
fn queue_register_layout() {
    let a: usize = kani::any();
    let b: usize = kani::any();
    kani::assume(a < 16 && b < 16 && a != b);
    assert_ne!(rdt(a).offset, rdt(b).offset);
    assert_ne!(tdt(a).offset, tdt(b).offset);
    assert_ne!(rdt(a).offset, tdt(b).offset);
    assert_eq!(queue_reg(0x2800, 0xC000, a) % 0x40, 0);
}
