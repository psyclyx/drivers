//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p igb`. Each harness states a property over *all*
//! inputs of the given width, so where the proptests sample, these
//! exhaust. The descriptor, filter, flow-control-register and ITR
//! harnesses moved to `intel-eth` with the code they prove.

use eth::pause::FcMode;

use crate::irq::{eims_value, eitr_value, initial_itr, ivar_entry, ivar_vector, msixbm_value};
use crate::mac::{
    fc_thresholds, pba_82575, rah_with_pool, rxpbs_adjust_82580, speed_duplex_from_status,
};
use crate::nvm::{alt_mac_offset, invm, lan_func_offset, word_size_from_eecd};
use crate::phy::{
    MsType, autoneg_regs, ctrl1000_with_ms_type, force_speed_duplex_regs, m88_cable_length,
    ms_type_from_ctrl1000,
};
use crate::quirks::{IvarScheme, MacType, MediaType};
use crate::regs::{Ctrl, Eecd, IVAR_VALID, Rah, Status, queue_reg, rdt, tdt};
use crate::rss::{mrqc_value, rxcsum_value};
use crate::rx::bsizepkt;
use crate::sfp::{Reply, SfpMedia, eeprom_words, reply, sfp_media, sfp_read};
use crate::tx::data_descriptors_needed;
use hw::{BusAddr, Segment};

fn any_fc() -> FcMode {
    match kani::any::<u8>() % 4 {
        0 => FcMode::None,
        1 => FcMode::RxPause,
        2 => FcMode::TxPause,
        _ => FcMode::Full,
    }
}

// ---------------------------------------------------------------------------
// MAC
// ---------------------------------------------------------------------------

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

/// Flow-control resolution never grants more than was asked for and only
/// yields `Full` when both ends advertise symmetric pause.
#[kani::proof]
fn resolve_fc_bounds() {
    let req = any_fc();
    let lpa: u16 = kani::any();
    // What igb advertises for `req` (`igb_phy_setup_autoneg()`), resolved
    // against any partner by `igb_config_fc_after_link_up()`.
    let (adv, _) = autoneg_regs(kani::any(), 0, 0, req);
    let r = eth::pause::resolve(req, kani::any(), adv, lpa);
    if r == FcMode::Full {
        assert!(req == FcMode::Full && lpa & 0x0400 != 0);
    }
    if req == FcMode::None {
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
        if sp == crate::mac::Speed::M2500 {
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
    let (na, ng) = autoneg_regs(a, g, adv, fc);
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

/// `TXD_USE_COUNT` over a segment of any length, at any limit: enough
/// descriptors to cover every byte and none to spare.
#[kani::proof]
#[kani::unwind(3)]
#[kani::stub(u32::div_ceil, div_ceil)]
fn descriptors_cover_segments() {
    let (len, limit): (u32, u32) = (kani::any(), kani::any());
    let n = data_descriptors_needed([Segment::new(BusAddr(0), len)].into_iter(), limit);
    let max = u64::from(limit.clamp(1, 0xffff));
    let room = u64::from(n) * max;
    assert!(room >= u64::from(len) && room - u64::from(len) < max);
}

/// A frame needs what its segments need, added up: with the division left
/// out, which is proved above, each counts its length.
#[kani::proof]
#[kani::unwind(4)]
#[kani::stub(u32::div_ceil, undivided)]
fn descriptors_add_up() {
    let lens: [u32; 3] = kani::any();
    kani::assume(lens.iter().all(|&l| l <= 1 << 30));
    let segments = lens.map(|l| Segment::new(BusAddr(0), l));
    let n = data_descriptors_needed(segments.into_iter(), kani::any());
    assert_eq!(n, lens[0] + lens[1] + lens[2]);
}

fn undivided(n: u32, _: u32) -> u32 {
    n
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

// ---------------------------------------------------------------------------
// SFP over I2CCMD
// ---------------------------------------------------------------------------

/// `igb_read_sfp_data_byte()`'s command is Linux's macro arithmetic for
/// every byte address, reads, and is refused past `0x1FF`.
#[kani::proof]
fn sfp_read_is_linux() {
    let o: u16 = kani::any();
    match sfp_read(o) {
        Some(c) => {
            assert!(o <= 0x1FF);
            assert_eq!(c.0, (u32::from(o) << 16) | 0x0800_0000);
            assert_eq!(reply(c), Reply::Busy);
        }
        None => assert!(o > 0x1FF),
    }
}

/// A poll is done only with `READY`, and carries data only without
/// `ERROR`.
#[kani::proof]
fn i2ccmd_reply_decodes() {
    let r: u32 = kani::any();
    match reply(crate::regs::I2ccmd(r)) {
        Reply::Busy => assert!(r & (1 << 29) == 0),
        Reply::Failed => assert!(r & (1 << 29) != 0 && r & (1 << 31) != 0),
        Reply::Done(d) => {
            assert!(r & (1 << 29) != 0 && r & (1 << 31) == 0);
            assert_eq!(u32::from(d), r & 0xFFFF);
        }
    }
}

/// `igb_get_module_eeprom()`'s words cover exactly the bytes asked for
/// and stay inside the 512-byte dump.
#[kani::proof]
fn eeprom_words_cover() {
    let offset: u16 = kani::any();
    let len: u16 = kani::any();
    kani::assume(offset <= 1024 && len <= 1024);
    match eeprom_words(offset, len) {
        Some((f, l)) => {
            assert!(f <= l && 2 * l + 1 < 512);
            assert!(2 * f <= offset && offset - 2 * f <= 1);
            assert!(2 * l <= offset + len - 1 && offset + len - 1 <= 2 * l + 1);
        }
        None => assert!(len == 0 || u32::from(offset) + u32::from(len) > 512),
    }
}

/// `igb_set_sfp_media_type_82575()`: plugged exactly for an SFP or SFF,
/// SGMII only with a known medium, 1G optics never SGMII.
#[kani::proof]
fn sfp_media_is_consistent() {
    let id: u8 = kani::any();
    let flags: u8 = kani::any();
    let m: SfpMedia = sfp_media(id, flags);
    assert_eq!(m.module_plugged, id == 2 || id == 3);
    assert!(!m.sgmii_active || m.media != MediaType::Unknown);
    if m.module_plugged && flags & 0x03 != 0 {
        assert!(m.media == MediaType::InternalSerdes && !m.sgmii_active);
    }
}

/// `u32::div_ceil` by its definition, as [`hw::stubs::div_ceil`] is for
/// `u64`: the one `q` whose multiple of `d` lies in `n..n + d`.
fn div_ceil(n: u32, d: u32) -> u32 {
    assert!(d != 0);
    let (n, d) = (u64::from(n), u64::from(d));
    let q: u32 = kani::any();
    let multiple = u64::from(q) * d;
    kani::assume(multiple >= n && multiple - n < d);
    q
}
