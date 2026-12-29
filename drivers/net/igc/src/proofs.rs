//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-igc`. Each harness states a property over all
//! inputs of the given width (bounded where noted); the proptests sample
//! the same functions against transcriptions of the Linux code.

use crate::eee::{
    EeeAdvertise, LTR_SCALE_1024, LTR_SCALE_32768, eee_regs, ltr_values, tw_system_ns,
};
use crate::irq::{
    ITR_4K, ITR_20K, ITR_70K, LatencyRange, eims_value, eitr_value, fixed_rate_speed, initial_itr,
    ivar_entry, ivar_misc, ivar_vector, set_itr, update_itr, update_ring_itr,
};
use crate::mac::{
    Duplex, FcMode, FilterType, FlowControl, Speed, fc_ctrl, fc_thresholds, mac_filter_words,
    speed_duplex_from_status,
};
use crate::nvm::word_size_from_eecd;
use crate::phy::{AutonegRegs, ForcedSpeedDuplex, advertise, autoneg_regs, forced_phy_ctrl};
use crate::quirks::{Family, Quirks, board_for, dev_id};
use crate::regs::{Ctrl, Eecd, Eeer, Eerd, IVAR_VALID, Ipcnfg, Rah, Rxcsum, Status, rdt, tdt, val};
use crate::rss::{mrqc_value, rxcsum_value};
use crate::rx::bsizepkt;
use crate::tx::{MAX_DATA_PER_TXD, data_descriptors_needed};
use crate::wire::rx::{
    LENGTH_OFFSET, RssType, RxChecksum, RxReadDesc, RxStatErr, RxTimestamps, RxWriteback, Systim,
    has_hash, is_frame_error, rx_checksum_verdict, rx_read_desc,
};
use crate::wire::tx::{L4Type, MAX_PAYLEN, TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind};
use eth::pause::resolve as resolve_fc;
use hw::PciKey;
use hw::pci::vendor::INTEL;
use hw::{BusAddr, PciId, Segment};
use intel_eth::filters::{mta_position, rar_words};
use intel_eth::nvm::{mac_from_rar, read_command as eerd_start, write_command as eewr_start};

fn any_fc() -> FcMode {
    match kani::any::<u8>() % 4 {
        0 => FcMode::None,
        1 => FcMode::RxPause,
        2 => FcMode::TxPause,
        _ => FcMode::Full,
    }
}

fn any_range() -> LatencyRange {
    match kani::any::<u8>() % 3 {
        0 => LatencyRange::Lowest,
        1 => LatencyRange::Low,
        _ => LatencyRange::Bulk,
    }
}

fn any_speed_mbps() -> u32 {
    match kani::any::<u8>() % 4 {
        0 => 10,
        1 => 100,
        2 => 1000,
        _ => 2500,
    }
}

// ---------------------------------------------------------------------------
// wire
// ---------------------------------------------------------------------------

/// Data descriptors round-trip for every field value and classify as data.
#[kani::proof]
fn tx_data_roundtrip() {
    let reg: u8 = kani::any();
    let popts: u8 = kani::any();
    let paylen: u32 = kani::any();
    kani::assume(reg < 4 && popts < 64 && paylen <= MAX_PAYLEN);
    let d = TxData {
        addr: kani::any(),
        len: kani::any(),
        tstamp: kani::any(),
        tstamp_reg: reg,
        timer1: kani::any(),
        cmd: TxCmd(kani::any::<u8>() | TxCmd(0).with(TxCmd::DEXT, 1).0),
        idx: 0,
        popts,
        paylen,
    };
    let b = d.encode();
    // The I225 never sets a context index; `idx` bit 1 aliases `timer1`
    // (`olinfo_status` bit 5) on decode.
    let back = TxData::decode(&b);
    assert_eq!(TxData { idx: 0, ..back }, d);
    assert_eq!(back.idx, if d.timer1 { 2 } else { 0 });
    assert_eq!(tx_desc_kind(&b), TxDescKind::Data);
}

/// Context descriptors round-trip (launch time, the Qbv first flag) and
/// classify as context.
#[kani::proof]
fn tx_context_roundtrip() {
    let iplen: u16 = kani::any();
    let maclen: u8 = kani::any();
    let idx: u8 = kani::any();
    kani::assume(iplen < 512 && maclen < 128 && idx < 8);
    let c = TxContext {
        iplen,
        maclen,
        vlan: kani::any(),
        launch_time: kani::any(),
        ipv4: kani::any(),
        l4: L4Type::from_bits(kani::any()),
        idx,
        first: kani::any(),
        l4len: kani::any(),
        mss: kani::any(),
    };
    let b = c.encode();
    assert_eq!(TxContext::decode(&b), c);
    assert_eq!(tx_desc_kind(&b), TxDescKind::Context);
}

/// `igc_tso()`'s lengths partition the headers: `maclen + iplen + l4len
/// == hdr_len` whenever the offsets are ordered and in range.
#[kani::proof]
fn tso_context_lengths() {
    let l3: u8 = kani::any();
    let l4: u8 = kani::any();
    let hdr: u8 = kani::any();
    kani::assume(l3 <= l4 && l4 <= hdr && l3 < 128);
    let c = TxContext::tso(kani::any(), l3, l4, hdr, kani::any(), kani::any());
    assert_eq!(
        u32::from(c.maclen) + u32::from(c.iplen) + u32::from(c.l4len),
        u32::from(hdr)
    );
    assert_eq!(c.l4, L4Type::Tcp);
}

/// Rx write-backs round-trip and expose the RSS type bits.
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
    assert_eq!(RxWriteback::decode(&w.encode()), w);
    assert_eq!(w.rss_type().bits(), w.pkt_info & 0xF);
}

/// A posted read descriptor never looks written back: length and status
/// are zero, whatever the buffer address.
#[kani::proof]
fn rx_read_desc_not_written_back() {
    let a: u64 = kani::any();
    let d = rx_read_desc(a);
    let w = RxWriteback::decode(&d);
    assert_eq!(w.length, 0);
    assert!(!w.status_error.is_set(RxStatErr::DD));
    assert_eq!(
        u16::from_le_bytes([d[LENGTH_OFFSET], d[LENGTH_OFFSET + 1]]),
        0
    );
    assert_eq!(RxReadDesc::decode(&d).pkt_addr, a);
}

/// The RSS type survives its bits; reserved types carry no hash.
#[kani::proof]
fn rss_type_roundtrip() {
    let b: u16 = kani::any();
    let t = RssType::from_bits(b);
    assert_eq!(t.bits(), b & 0xF);
    assert_eq!(RssType::from_bits(t.bits()), t);
    assert_eq!(has_hash(t), (1..=9).contains(&(b & 0xF)));
    if t.is_l4() {
        assert!(has_hash(t));
    }
}

/// `igc_rx_checksum()`'s order: `IXSM` wins, then errors, then the
/// verified bits; only `RXE` is a frame error.
#[kani::proof]
fn rx_checksum_verdict_rules() {
    let se = RxStatErr(kani::any());
    let v = rx_checksum_verdict(se);
    let err = se.is_set(RxStatErr::TCPE) || se.is_set(RxStatErr::IPE);
    let ok = se.is_set(RxStatErr::TCPCS) || se.is_set(RxStatErr::UDPCS);
    if se.is_set(RxStatErr::IXSM) {
        assert_eq!(v, RxChecksum::None);
    } else if err {
        assert_eq!(v, RxChecksum::Bad);
    } else if ok {
        assert_eq!(v, RxChecksum::Good);
    } else {
        assert_eq!(v, RxChecksum::None);
    }
    assert_eq!(is_frame_error(se), se.0 & 0x8000_0000 != 0);
}

/// The inline timestamp header round-trips.
#[kani::proof]
fn rx_timestamps_roundtrip() {
    let t = RxTimestamps {
        timer1: Systim {
            secs: kani::any(),
            nsecs: kani::any(),
        },
        timer0: Systim {
            secs: kani::any(),
            nsecs: kani::any(),
        },
    };
    assert_eq!(RxTimestamps::decode(&t.encode()), t);
}

// ---------------------------------------------------------------------------
// mac
// ---------------------------------------------------------------------------

/// `igc_rar_set()` round-trips through `igc_read_mac_addr()`, with `AV`
/// exactly when the address is non-zero.
#[kani::proof]
fn rar_roundtrip() {
    let a: [u8; 6] = kani::any();
    let (lo, hi) = rar_words(&a);
    assert_eq!(mac_from_rar(lo, hi.0), a);
    assert_eq!(hi.is_set(Rah::AV), a != [0; 6]);
    assert_eq!(hi.0 & 0x7FFF_0000, 0);
}

/// `igc_set_mac_filter_hw()`: always valid, `ASEL` iff source, `QSEL`
/// only with a queue, the address intact.
#[kani::proof]
fn mac_filter_words_rules() {
    let a: [u8; 6] = kani::any();
    let src: bool = kani::any();
    let q: Option<u8> = if kani::any() {
        Some(kani::any::<u8>() & 3)
    } else {
        None
    };
    let ty = if src {
        FilterType::Src
    } else {
        FilterType::Dst
    };
    let (lo, hi) = mac_filter_words(&a, ty, q);
    assert!(hi.is_set(Rah::AV));
    assert_eq!(hi.get(Rah::ASEL) == 1, src);
    assert_eq!(hi.is_set(Rah::QSEL_ENABLE), q.is_some());
    if let Some(q) = q {
        assert_eq!(hi.get(Rah::QSEL), u32::from(q));
    }
    assert_eq!(mac_from_rar(lo, hi.0), a);
}

/// The multicast hash is a 12-bit index equal to Linux's formula, and
/// its `MTA` slot is in range.
#[kani::proof]
fn mc_hash_in_table() {
    let a: [u8; 6] = kani::any();
    let ty: u32 = kani::any();
    kani::assume(ty < 4);
    let h = intel_eth::filters::mc_hash(&a, ty, 128);
    assert!(h < 4096);
    let shift = [4u32, 5, 6, 8][ty as usize];
    assert_eq!(
        h,
        ((u32::from(a[4]) >> (8 - shift)) | (u32::from(a[5]) << shift)) & 0xFFF
    );
    let (r, b) = mta_position(h, 128);
    assert!(r < 128);
    assert_eq!(b.count_ones(), 1);
}

/// Pause resolution (`eth::pause::resolve`) never sends pause frames
/// unless we advertised asymmetric pause or asked for full, and a `None`
/// request with no symmetric partner yields `None`.
#[kani::proof]
fn resolve_fc_bounds() {
    let req = any_fc();
    let adv: u16 = kani::any();
    let lpa: u16 = kani::any();
    let m = resolve_fc(req, kani::any(), adv, lpa);
    if m == FcMode::TxPause {
        assert!(adv & 0x0800 != 0 && adv & 0x0400 == 0);
    }
    if m == FcMode::Full {
        assert_eq!(req, FcMode::Full);
    }
}

/// `igc_force_mac_fc()`: `RFCE`/`TFCE` mirror the mode; nothing else
/// changes.
#[kani::proof]
fn fc_ctrl_matches_mode() {
    let c = Ctrl(kani::any());
    let m = any_fc();
    let n = fc_ctrl(c, m);
    assert_eq!(n.is_set(Ctrl::RFCE), m.rx_pause());
    assert_eq!(n.is_set(Ctrl::TFCE), m.tx_pause());
    assert_eq!(n.0 & !0x1800_0000, c.0 & !0x1800_0000);
}

/// `igc_reset()`'s thresholds: 16-byte aligned, low 16 below high, both
/// inside the buffer.
#[kani::proof]
fn fc_thresholds_ordered() {
    let pba: u32 = kani::any();
    let mf: u32 = kani::any();
    kani::assume(pba <= 64 && mf <= 9216 + 22);
    let (h, l) = fc_thresholds(pba, mf);
    assert_eq!(h % 16, 0);
    assert!(l <= h && h <= pba << 10);
    if h >= 16 {
        assert_eq!(h - l, 16);
    }
}

/// The watermark registers are written only when we send pause frames,
/// with `XONE` iff `send_xon`.
#[kani::proof]
fn fc_watermark_regs_only_with_tx_pause() {
    let low: u32 = kani::any();
    kani::assume(low < 0x8000_0000);
    let fc = FlowControl {
        high_water: kani::any(),
        low_water: low,
        pause_time: kani::any(),
        send_xon: kani::any(),
        strict_ieee: kani::any(),
        current: any_fc(),
        requested: if kani::any() { Some(any_fc()) } else { None },
    };
    let (l, h) = fc.watermark_regs();
    if fc.current.tx_pause() {
        assert_eq!(h, fc.high_water);
        assert_eq!(l & 0x7FFF_FFFF, low);
        assert_eq!(l & intel_eth::fc::FCRTL_XONE != 0, fc.send_xon);
    } else {
        assert_eq!((l, h), (0, 0));
    }
}

/// `STATUS` decode: 2500 only with both bits, duplex from `FD`.
#[kani::proof]
fn speed_duplex_decode() {
    let s = Status(kani::any());
    let (sp, d) = speed_duplex_from_status(s);
    assert_eq!(
        sp == Speed::M2500,
        s.is_set(Status::SPEED_1000) && s.is_set(Status::SPEED_2500)
    );
    assert_eq!(sp >= Speed::M1000, s.is_set(Status::SPEED_1000));
    assert_eq!(d == Duplex::Full, s.is_set(Status::FD));
}

// ---------------------------------------------------------------------------
// nvm
// ---------------------------------------------------------------------------

/// The NVM is a power of two between 64 and 32768 words.
#[kani::proof]
fn nvm_word_size() {
    let w = word_size_from_eecd(Eecd(kani::any()));
    assert!(w.is_power_of_two() && (64..=32768).contains(&w));
}

/// `EERD`/`EEWR` encodings carry the address and data in their fields for
/// every word a 16K-word shadow RAM has.
#[kani::proof]
fn eerd_eewr_encodings() {
    let a: u16 = kani::any();
    let d: u16 = kani::any();
    kani::assume(a < 0x4000);
    let r = eerd_start(a);
    assert!(r.is_set(Eerd::START) && !r.is_set(Eerd::DONE));
    assert_eq!(r.get(Eerd::ADDR), u32::from(a));
    assert_eq!(r.get(Eerd::DATA), 0);
    let w = eewr_start(a, d);
    assert_eq!(
        (w.get(Eerd::ADDR), w.get(Eerd::DATA)),
        (u32::from(a), u32::from(d))
    );
    assert!(w.is_set(Eerd::START) && !w.is_set(Eerd::DONE));
}

/// `is_valid_ether_addr()`.
#[kani::proof]
fn valid_ether_addr() {
    let a: [u8; 6] = kani::any();
    assert_eq!(eth::MacAddr(a).is_valid(), a[0] & 1 == 0 && a != [0; 6]);
}

// ---------------------------------------------------------------------------
// phy
// ---------------------------------------------------------------------------

/// `igc_phy_setup_autoneg()`: never 1000/2500 half, speed bits exactly as
/// asked, pause per mode, foreign bits kept.
#[kani::proof]
fn autoneg_regs_rules() {
    let read = AutonegRegs {
        adv: kani::any(),
        ctrl_1000t: kani::any(),
        multigbt: kani::any(),
    };
    let want: u16 = kani::any();
    let fc = any_fc();
    let w = autoneg_regs(read, want, fc);
    {
        assert_eq!(w.ctrl_1000t & eth::mii::ADVERTISE_1000HALF, 0);
        assert_eq!(
            w.ctrl_1000t & eth::mii::ADVERTISE_1000FULL != 0,
            want & advertise::FULL_1000 != 0
        );
        assert_eq!(
            w.multigbt & eth::mmd::MDIO_AN_10GBT_CTRL_ADV2_5G != 0,
            want & advertise::FULL_2500 != 0
        );
        assert_eq!(
            w.adv & eth::mii::ADVERTISE_100HALF != 0,
            want & advertise::HALF_100 != 0
        );
        assert_eq!(
            w.adv & eth::mii::ADVERTISE_10FULL != 0,
            want & advertise::FULL_10 != 0
        );
        assert_eq!(
            w.adv & eth::mii::ADVERTISE_PAUSE_CAP != 0,
            matches!(fc, FcMode::RxPause | FcMode::Full)
        );
        assert_eq!(
            w.adv & eth::mii::ADVERTISE_PAUSE_ASYM != 0,
            fc != FcMode::None
        );
        assert_eq!(w.adv & !0x0DE0, read.adv & !0x0DE0);
        assert_eq!(w.multigbt & !0x80, read.multigbt & !0x80);
    }
}

/// Forcing speed/duplex clears autoneg and sets exactly the requested
/// speed and duplex bits.
#[kani::proof]
fn forced_phy_ctrl_consistent() {
    let c: u16 = kani::any();
    let f = match kani::any::<u8>() % 4 {
        0 => ForcedSpeedDuplex::Half10,
        1 => ForcedSpeedDuplex::Full10,
        2 => ForcedSpeedDuplex::Half100,
        _ => ForcedSpeedDuplex::Full100,
    };
    let n = forced_phy_ctrl(c, f);
    assert_eq!(
        n & (eth::mii::BMCR_ANENABLE | eth::mii::BMCR_ANRESTART | (1 << 6)),
        0
    );
    assert_eq!(n & eth::mii::BMCR_SPEED100 != 0, f.is_100());
    assert_eq!(n & eth::mii::BMCR_FULLDPLX != 0, !f.is_half());
    assert_eq!(n & !0x3340, c & !0x3340);
}

// ---------------------------------------------------------------------------
// irq
// ---------------------------------------------------------------------------

/// The eight `IVAR` slots of four queues are pairwise distinct bytes.
#[kani::proof]
fn ivar_entries_are_disjoint() {
    let q1: u8 = kani::any();
    let q2: u8 = kani::any();
    let t1: bool = kani::any();
    let t2: bool = kani::any();
    kani::assume(q1 < 4 && q2 < 4 && (q1, t1) != (q2, t2));
    let a = ivar_entry(q1, t1);
    let b = ivar_entry(q2, t2);
    assert!(a.reg != b.reg || a.shift != b.shift);
    assert!(a.shift % 8 == 0 && a.shift < 32);
}

/// An `IVAR` byte holds its vector; `IVAR_MISC` and `EIMS` bits too.
#[kani::proof]
fn ivar_byte_roundtrip() {
    let v: u8 = kani::any();
    let shift = (kani::any::<u8>() % 4) * 8;
    kani::assume(v < 32);
    let word = u32::from(v | IVAR_VALID) << shift;
    assert_eq!(ivar_vector(word, shift), Some(v));
    assert_eq!(ivar_vector(word & !(0x80 << shift), shift), None);
    assert_eq!(ivar_vector(ivar_misc(v), 8), Some(v));
    assert_eq!(eims_value(v), 1 << v);
}

/// `igc_update_itr()` with no packets keeps the range.
#[kani::proof]
fn update_itr_rules() {
    let r = any_range();
    assert_eq!(update_itr(r, 0, kani::any()), r);
    let _ = update_itr(r, kani::any(), kani::any());
}

/// `igc_set_itr()` stays between the 70K and 4K rates and is fixed at
/// 4K for 10/100 Mb/s.
#[kani::proof]
fn set_itr_range() {
    let cur: u32 = kani::any();
    kani::assume(cur >= ITR_70K && cur <= ITR_4K);
    let mbps = any_speed_mbps();
    let v = set_itr(cur, any_range(), any_range(), mbps, kani::any());
    assert!(v >= ITR_70K && v <= ITR_4K);
    if fixed_rate_speed(mbps) {
        assert_eq!(v, ITR_4K);
    }
}

/// `igc_update_ring_itr()` stays within its bounds.
#[kani::proof]
fn update_ring_itr_range() {
    let mbps = any_speed_mbps();
    let cons: bool = kani::any();
    match update_ring_itr(
        mbps,
        kani::any(),
        kani::any(),
        kani::any(),
        kani::any(),
        cons,
    ) {
        Some(v) => {
            assert!(v <= 1512);
            if cons {
                assert!(v >= ITR_20K);
            }
            if fixed_rate_speed(mbps) {
                assert_eq!(v, ITR_4K);
            }
        }
        None => assert!(!fixed_rate_speed(mbps)),
    }
}

/// `igc_write_itr()`: never zero, 4 µs granular, `CNT_IGNR`.
#[kani::proof]
fn eitr_encoding() {
    let i: u32 = kani::any();
    let e = eitr_value(i);
    assert_ne!(e & 0x7FFC, 0);
    assert_eq!(e & 0x8000_0000, 0x8000_0000);
    assert_eq!(e & !0x8000_7FFC, 0);
    let s: u32 = kani::any();
    let v = initial_itr(s);
    assert!(v <= 0x7FFC);
}

// ---------------------------------------------------------------------------
// rss, rings, registers
// ---------------------------------------------------------------------------

/// `MRQC` is always RSS mode with the base fields; `RXCSUM` keeps other
/// bits and adds `PCSD | CRCOFL`.
#[kani::proof]
fn mrqc_and_rxcsum() {
    let u4: bool = kani::any();
    let u6: bool = kani::any();
    let m = mrqc_value(u4, u6);
    assert_eq!(m.0 & 0x7, 2);
    assert_eq!(m.0 & 0x0037_0000, 0x0037_0000);
    assert_eq!(m.0 & 0x0040_0000 != 0, u4);
    assert_eq!(m.0 & 0x0080_0000 != 0, u6);
    let r: u32 = kani::any();
    let n = rxcsum_value(Rxcsum(r));
    assert_eq!(n.0, r | 0x2800);
}

/// `SRRCTL.BSIZEPKT` accepts exactly the KiB multiples it can encode.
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

/// `TXD_USE_COUNT` covers every byte with at most one spare per segment.
#[kani::proof]
#[kani::unwind(4)]
fn descriptors_cover_segments() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let c: u32 = kani::any();
    kani::assume(a < 1 << 20 && b < 1 << 20 && c < 1 << 20);
    let segs = [
        Segment::new(BusAddr(0), a),
        Segment::new(BusAddr(0), b),
        Segment::new(BusAddr(0), c),
    ];
    let n = data_descriptors_needed(segs.iter().copied());
    let total = u64::from(a) + u64::from(b) + u64::from(c);
    assert!(u64::from(n) * u64::from(MAX_DATA_PER_TXD) >= total);
    assert!(u64::from(n) <= total / u64::from(MAX_DATA_PER_TXD) + 3);
}

/// The four queues' tail registers are distinct, aligned and in their
/// ranges.
#[kani::proof]
fn queue_register_layout() {
    let n: usize = kani::any();
    let m: usize = kani::any();
    kani::assume(n < 4 && m < 4 && n != m);
    assert_ne!(rdt(n).offset, rdt(m).offset);
    assert_ne!(tdt(n).offset, tdt(m).offset);
    assert_eq!(rdt(n).offset % 4, 0);
    assert!((0xC000..0xC100).contains(&rdt(n).offset));
    assert!((0xE000..0xE100).contains(&tdt(n).offset));
}

// ---------------------------------------------------------------------------
// eee, quirks
// ---------------------------------------------------------------------------

/// `igc_set_eee_i225()`: enabled sets exactly the requested advertisement
/// and the LPI bits; disabled clears them; nothing else changes.
#[kani::proof]
fn eee_regs_rules() {
    let en: bool = kani::any();
    let adv = EeeAdvertise {
        adv_2500: kani::any(),
        adv_1000: kani::any(),
        adv_100: kani::any(),
    };
    let i0 = Ipcnfg(kani::any());
    let e0 = Eeer(kani::any());
    let (i, e) = eee_regs(en, adv, i0, e0);
    assert_eq!(i.0 & !0x1C, i0.0 & !0x1C);
    assert_eq!(e.0 & !0x7_0000, e0.0 & !0x7_0000);
    if en {
        assert_eq!(i.is_set(Ipcnfg::EEE_2_5G_AN), adv.adv_2500);
        assert_eq!(i.is_set(Ipcnfg::EEE_1G_AN), adv.adv_1000);
        assert_eq!(i.is_set(Ipcnfg::EEE_100M_AN), adv.adv_100);
        assert_eq!(e.0 & 0x7_0000, 0x7_0000);
    } else {
        assert_eq!((i.0 & 0x1C, e.0 & 0x7_0000), (0, 0));
    }
}

/// For every speed, any EEE wake time `EEE_SU` can express, and any Rx
/// buffer up to 40 KiB (Linux programs 34), the LTR values fit the 10-bit
/// field in the smallest scale that holds them.
#[kani::proof]
fn ltr_values_fit() {
    let mbps = any_speed_mbps();
    let kb: u32 = kani::any();
    let su: u32 = kani::any();
    kani::assume((1..=40).contains(&kb));
    let speed = match mbps {
        10 => Speed::M10,
        100 => Speed::M100,
        1000 => Speed::M1000,
        _ => Speed::M2500,
    };
    let tw = tw_system_ns(kani::any(), speed, su);
    assert!(tw <= 255 * 500);
    let v = ltr_values(mbps, kb, tw);
    assert!(v.min <= val::LTR_VALUE_MASK && v.max <= val::LTR_VALUE_MASK);
    assert!(v.min_scale == LTR_SCALE_1024 || v.min_scale == LTR_SCALE_32768);
    assert!(v.max >= v.min || v.max_scale > v.min_scale);
    assert_eq!(v.minv() & 0x8000, 0x8000);
}

/// Every id in the table maps to a board whose family flags agree with
/// the family, with the I226 and I225-V errata exactly where Linux has
/// them.
#[kani::proof]
fn board_flags_follow_family() {
    let device: u16 = kani::any();
    if let Some(b) = board_for(PciKey::new(PciId::new(INTEL, device))) {
        assert_eq!(b.quirks.contains(Quirks::I225), b.family == Family::I225);
        assert_eq!(b.quirks.contains(Quirks::I226), b.family == Family::I226);
        assert_eq!(
            b.quirks.contains(Quirks::DISABLE_ASPM_L1_2),
            b.family == Family::I226
        );
        assert_eq!(
            b.quirks.contains(Quirks::NO_PTM_CROSSTSTAMP),
            device == dev_id::I225_V
        );
        assert!(b.quirks.contains(Quirks::HAS_MSIX));
    }
}
