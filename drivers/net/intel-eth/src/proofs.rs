//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p intel-eth`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust. Most moved here from halos-igb with the code they prove.

use eth::pause::FcMode;

use crate::desc::rx::{
    RssType, RxChecksum, RxReadDesc, RxStatErr, RxWriteback, rx_checksum_verdict, rx_read_desc,
};
use crate::desc::tx::{L4Type, MAX_PAYLEN, TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind};
use crate::fc::{FlowControl, advertisement, from_nvm_word0f};
use crate::filters::{mc_hash, mta_position, rar_words, vfta_index};
use crate::itr::{
    ITR_4K, ITR_20K, ITR_70K, LatencyRange, eitr_interval, initial_itr, set_itr, update_itr,
    update_ring_itr,
};
use crate::nvm::{check_range, mac_from_rar, mac_from_words, read_command, write_command};
use crate::regs::{Eerd, Mdic, Mrqc, Rah};
use crate::rss::{RetaLayout, mrqc_value};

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

// ---------------------------------------------------------------------------
// descriptors
// ---------------------------------------------------------------------------

/// Advanced data descriptors round-trip for every field value the hardware
/// can hold (with `timer1` and the 82575 `idx` agreeing on their shared
/// bit), and are always classified as data descriptors.
#[kani::proof]
fn tx_data_roundtrip() {
    let idx: u8 = kani::any();
    let popts: u8 = kani::any();
    let paylen: u32 = kani::any();
    let reg: u8 = kani::any();
    let timer1: bool = kani::any();
    kani::assume(idx < 8 && popts < 64 && paylen <= MAX_PAYLEN && reg < 4);
    kani::assume((idx & 2 != 0) == timer1);
    let d = TxData {
        addr: kani::any(),
        len: kani::any(),
        tstamp: kani::any(),
        tstamp_reg: reg,
        timer1,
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
        launch_time: kani::any(),
        ipv4: kani::any(),
        l4: L4Type::from_bits(l4),
        idx,
        first: kani::any(),
        l4len: kani::any(),
        mss: kani::any(),
    };
    let b = c.encode();
    assert_eq!(TxContext::decode(&b), c);
    assert_eq!(tx_desc_kind(&b), TxDescKind::Context);
}

/// The TSO context: header lengths partition `hdr_len`.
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

/// A posted read descriptor has `DD` clear whatever the address.
#[kani::proof]
fn rx_read_desc_has_no_dd() {
    let addr: u64 = kani::any();
    let b = rx_read_desc(addr);
    let d = RxReadDesc::decode(&b);
    assert_eq!(d.pkt_addr, addr);
    assert_eq!(d.hdr_addr, 0);
    let w = RxWriteback::decode(&b);
    assert!(!w.status_error.is_set(RxStatErr::DD));
    let h = RxReadDesc {
        pkt_addr: addr,
        hdr_addr: kani::any(),
    };
    assert!(
        !RxWriteback::decode(&h.encode())
            .status_error
            .is_set(RxStatErr::DD)
    );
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
// filters and flow control
// ---------------------------------------------------------------------------

/// `RAL`/`RAH` hold the address and `mac_from_rar` reads it back; `AV`
/// is set exactly for non-zero addresses.
#[kani::proof]
fn rar_roundtrip() {
    let a: [u8; 6] = kani::any();
    let (lo, hi) = rar_words(&a);
    assert_eq!(mac_from_rar(lo, hi.0), a);
    assert_eq!(hi.is_set(Rah::AV), a != [0; 6]);
    let w = [
        u16::from_le_bytes([a[0], a[1]]),
        u16::from_le_bytes([a[2], a[3]]),
        u16::from_le_bytes([a[4], a[5]]),
    ];
    assert_eq!(mac_from_words(w), a);
}

/// The multicast hash always indexes the table (32, 64 or 128 words), and
/// filter type 0 on 128 words is Linux's `(a[4] >> 4) | (a[5] << 4)`.
#[kani::proof]
fn mc_hash_in_table() {
    let a: [u8; 6] = kani::any();
    let ty: u32 = kani::any();
    let sz: u16 = match kani::any::<u8>() % 3 {
        0 => 32,
        1 => 64,
        _ => 128,
    };
    let h = mc_hash(&a, ty, sz);
    assert!(h < u32::from(sz) * 32);
    let (reg, bit) = mta_position(h, sz);
    assert!(reg < usize::from(sz) && bit.count_ones() == 1);
    if ty & 3 == 0 && sz == 128 {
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

/// `FCRTL`/`FCRTH` are zero unless we send pause frames.
#[kani::proof]
fn fc_watermark_regs_only_with_tx_pause() {
    let fc = FlowControl {
        high_water: kani::any(),
        low_water: kani::any::<u32>() & 0xFFF0,
        pause_time: kani::any(),
        send_xon: kani::any(),
        strict_ieee: kani::any(),
        requested: None,
        current: any_fc(),
    };
    let (l, h) = fc.watermark_regs();
    if !fc.current.tx_pause() {
        assert_eq!((l, h), (0, 0));
    } else {
        assert_eq!(h, fc.high_water);
        assert_eq!(l & 0x7FFF_FFFF, fc.low_water);
        assert_eq!(l >> 31 == 1, fc.send_xon);
    }
}

/// The Intel advertisement: pause capability exactly when we receive
/// pause frames; asymmetric exactly when not `None`. Asking for none and
/// resolving gives none; the NVM word always decodes to a mode the
/// advertisement can express.
#[kani::proof]
fn pause_advertisement() {
    let m = any_fc();
    let a = advertisement(m);
    assert_eq!(a & 0x0400 != 0, m.rx_pause());
    assert_eq!(a & 0x0800 != 0, m != FcMode::None);
    let lpa: u16 = kani::any();
    if m == FcMode::None {
        assert_eq!(eth::pause::resolve(m, kani::any(), a, lpa), FcMode::None);
    }
    let n = from_nvm_word0f(kani::any());
    assert!(n != FcMode::RxPause);
}

// ---------------------------------------------------------------------------
// interrupt moderation
// ---------------------------------------------------------------------------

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

/// `*_set_itr()` always lands on one of the three rates (or keeps the
/// current value), and unmoderated always on 4000/s.
#[kani::proof]
fn set_itr_range() {
    let cur: u32 = kani::any();
    kani::assume(cur <= 0x7FFC);
    let moderated: bool = kani::any();
    let v = set_itr(cur, any_range(), any_range(), moderated, kani::any());
    assert!(v == cur || v == ITR_4K || v == ITR_20K || v == ITR_70K);
    if !moderated {
        assert!(v == ITR_4K || v == cur);
    }
}

/// `*_update_ring_itr()` stays within what Linux can program (at most
/// 3000/2) and respects conservative mode's floor.
#[kani::proof]
fn update_ring_itr_range() {
    let conservative: bool = kani::any();
    let moderated: bool = kani::any();
    if let Some(v) = update_ring_itr(
        moderated,
        kani::any(),
        kani::any(),
        kani::any(),
        kani::any(),
        conservative,
    ) {
        assert!(v <= 1500);
        if !moderated {
            assert_eq!(v, ITR_4K);
        } else if conservative {
            assert!(v >= ITR_20K);
        }
    }
}

/// The programmed interval is never zero and stays in bits 14:2.
#[kani::proof]
fn eitr_interval_encoding() {
    let v = eitr_interval(kani::any());
    assert!(v != 0 && v & !0x7FFC == 0);
    let i = initial_itr(kani::any());
    assert!(i & 3 == 0 && i <= 0x7FFC);
}

// ---------------------------------------------------------------------------
// RSS, NVM, MDIC
// ---------------------------------------------------------------------------

/// `MRQC` always hashes the five TCP/IP fields, the UDP fields exactly on
/// request, and carries the mode.
#[kani::proof]
fn mrqc_fields() {
    let u4: bool = kani::any();
    let u6: bool = kani::any();
    let mode: u32 = kani::any::<u32>() & 7;
    let m = mrqc_value(u4, u6, mode);
    assert_eq!(m.get(Mrqc::ENABLE), mode);
    assert!(m.is_set(Mrqc::RSS_FIELD_IPV4) && m.is_set(Mrqc::RSS_FIELD_IPV6_TCP_EX));
    assert_eq!(m.is_set(Mrqc::RSS_FIELD_IPV4_UDP), u4);
    assert_eq!(m.is_set(Mrqc::RSS_FIELD_IPV6_UDP), u6);
}

/// One `RETA` entry: the layout's shift and mask place the queue in its
/// byte without touching the neighbours.
#[kani::proof]
fn reta_entry_placement() {
    let q: u8 = kani::any();
    let hi: bool = kani::any();
    let layout = if hi {
        RetaLayout::HIGH2
    } else {
        RetaLayout::LOW3
    };
    kani::assume(q <= layout.mask);
    let byte = (u32::from(q) << layout.shift) & 0xFF;
    assert_eq!(((byte as u8) >> layout.shift) & layout.mask, q);
}

/// The NVM range check accepts exactly the non-empty in-bounds intervals.
#[kani::proof]
fn nvm_range_check() {
    let ws: u16 = kani::any();
    let off: u16 = kani::any();
    let n: u16 = kani::any();
    let ok = n > 0 && u32::from(off) + u32::from(n) <= u32::from(ws);
    assert_eq!(check_range(ws, off, n).is_ok(), ok);
}

/// `EERD`/`EEWR` and `MDIC` commands carry address and data in their
/// fields and set exactly one start or opcode.
#[kani::proof]
fn command_encodings() {
    let a: u16 = kani::any();
    kani::assume(a < 1 << 14);
    let d: u16 = kani::any();
    let r = read_command(a);
    assert_eq!(r.get(Eerd::ADDR), u32::from(a));
    assert!(r.is_set(Eerd::START) && !r.is_set(Eerd::DONE));
    let w = write_command(a, d);
    assert_eq!(w.get(Eerd::DATA), u32::from(d));
    let phy: u8 = kani::any();
    let reg: u32 = kani::any();
    kani::assume(phy < 32 && reg < 32);
    let m = crate::mdic::write_command(phy, reg, d);
    assert_eq!(m.get(Mdic::PHY), u32::from(phy));
    assert_eq!(m.get(Mdic::REG), reg);
    assert_eq!(m.get(Mdic::DATA), u32::from(d));
    assert_eq!(m.get(Mdic::OP), Mdic::OP_WRITE);
    assert!(!m.is_set(Mdic::READY) && !m.is_set(Mdic::ERROR));
    assert_eq!(
        crate::mdic::read_command(phy, reg).get(Mdic::OP),
        Mdic::OP_READ
    );
}

/// The MDIC retry policy: a transaction is tried at most `retries + 1`
/// times, a gone device exactly once, and every other failure is retried
/// while attempts remain (`e1000e_read_phy_reg_mdic()`'s
/// `retry_counter <= retry_max`).
#[kani::proof]
fn mdic_retry_policy() {
    use hw::error::Kind;
    let retries: u32 = kani::any();
    let attempt: u32 = kani::any();
    let gone: bool = kani::any();
    let kind = if gone { Kind::Gone } else { Kind::Device };
    let r = crate::mdic::should_retry(kind, attempt, retries);
    assert_eq!(r, !gone && attempt < retries);
}
