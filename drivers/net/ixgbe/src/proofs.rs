//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p ixgbe`. Each harness states a property over every
//! input of the given width; the proptests beside the code sample the
//! same properties. The descriptor codecs, filter encodings and RSS key
//! packing are `intel_eth`'s and proved there.

use eth::Speed;

use crate::irq::{
    Direction, decode_eicr, eims_other_causes, eitr_value, ivar_entry, ivar_misc_entry, ivar_vector,
};
use crate::link::{LinkSpeeds, autoc_for_speed, decode_links};
use crate::mdio::command;
use crate::quirks::MacType;
use crate::regs::{
    Autoc, EITR_CNT_WDIS, IVAR_ALLOC_VAL, Links, MAX_EITR, Msca, eicr, eitr, rdt, srrctl, tdt,
};
use crate::rx::bsizepkt;
use crate::sem::{gssr, masks};
use crate::tx::{MAX_DATA_PER_TXD, data_descriptors_needed};
use crate::wire::hostif::{MAX_READ_WORDS, decode_read_shadow_ram, read_shadow_ram};
use crate::wire::rx::{RxChecksum, RxStatErr, rx_checksum_verdict};
use crate::wire::sfp::{
    SFP_TYPE_UNKNOWN, SffId, SfpKind, SfpPolicy, classify, wants_cable_spec, wants_sm_length,
};
use hw::{BusAddr, Segment};

fn any_mac() -> MacType {
    match kani::any::<u8>() % 5 {
        0 => MacType::I82599,
        1 => MacType::X540,
        2 => MacType::X550,
        3 => MacType::X550EmX,
        _ => MacType::X550EmA,
    }
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

/// Every queue cause has its own `IVAR` byte: the 256 (queue, direction)
/// pairs map injectively into 64 registers × 4 bytes.
#[kani::proof]
fn ivar_placement_is_injective() {
    let (q1, q2): (u8, u8) = (kani::any(), kani::any());
    kani::assume(q1 < 128 && q2 < 128);
    let d = |b: bool| if b { Direction::Tx } else { Direction::Rx };
    let (t1, t2): (bool, bool) = (kani::any(), kani::any());
    let a = ivar_entry(q1, d(t1));
    let b = ivar_entry(q2, d(t2));
    assert!(a.reg.offset >= 0x900 && a.reg.offset < 0x900 + 64 * 4);
    assert!(a.shift % 8 == 0 && a.shift <= 24);
    if (q1, t1) != (q2, t2) {
        assert!(a.reg.offset != b.reg.offset || a.shift != b.shift);
    }
    assert!(ivar_misc_entry(1).shift == 8);
}

/// `ixgbe_set_ivar()`'s byte replacement: the vector reads back allocated
/// and the other three bytes are untouched.
#[kani::proof]
fn ivar_write_replaces_one_byte() {
    let word: u32 = kani::any();
    let vector: u8 = kani::any();
    kani::assume(vector < 64);
    let shift = (kani::any::<u8>() % 4) * 8;
    let new = (word & !(0xFF << shift)) | (u32::from(vector | IVAR_ALLOC_VAL) << shift);
    assert_eq!(ivar_vector(new, shift), Some(vector));
    let mask = !(0xFFu32 << shift);
    assert_eq!(new & mask, word & mask);
}

/// `ixgbe_write_eitr()` never writes outside the interval and `WDIS`.
#[kani::proof]
fn eitr_value_stays_in_its_fields() {
    let itr: u32 = kani::any();
    let v = eitr_value(itr);
    assert_eq!(v & !(MAX_EITR | EITR_CNT_WDIS), 0);
    assert!(v & EITR_CNT_WDIS != 0);
    let n: usize = kani::any();
    kani::assume(n < 64);
    let o = eitr(n).offset;
    assert!((0x820..0x880).contains(&o) || (0x12300..0x12400).contains(&o));
}

/// An `EICR` value decodes to exactly its bits: queues are the low 16,
/// the link change is `LSC`, and an SDP pin is a module event only on
/// the MACs with a module pin there.
#[kani::proof]
fn eicr_decode_is_faithful() {
    let v: u32 = kani::any();
    let mac = any_mac();
    let ev = decode_eicr(v, mac);
    assert_eq!(ev.asserted, v != 0);
    assert_eq!(u32::from(ev.queues), v & 0xFFFF);
    assert_eq!(ev.link_change, v & eicr::LSC != 0);
    if mac == MacType::X540 || mac == MacType::X550 {
        assert!(!ev.module_change);
    }
    let lsc: bool = kani::any();
    let m = eims_other_causes(kani::any(), lsc);
    assert_eq!(m & eicr::LSC != 0, lsc);
    assert_eq!(m & eicr::RTX_QUEUE & !0xFFFF, 0);
}

// ---------------------------------------------------------------------------
// Link
// ---------------------------------------------------------------------------

/// `LINKS` decode: up is bit 30; 10G/1G/100M from bits 29:28 with X550's
/// non-standard flag turning 10G into 2.5G and 100M into 5G only on
/// X550 and later.
#[kani::proof]
fn links_decode_follows_check_mac_link() {
    let raw: u32 = kani::any();
    let mac = any_mac();
    let ten: bool = kani::any();
    let s = decode_links(Links(raw), mac, ten);
    assert_eq!(s.up, raw & 0x4000_0000 != 0);
    let non_std = raw & 0x0800_0000 != 0 && mac.at_least(MacType::X550);
    let expect = match (raw >> 28) & 3 {
        3 if non_std => Some(Speed::M2500),
        3 => Some(Speed::M10000),
        2 => Some(Speed::M1000),
        1 if non_std => Some(Speed::M5000),
        1 => Some(Speed::M100),
        _ if ten => Some(Speed::M10),
        _ => None,
    };
    assert_eq!(s.speed, expect);
}

/// `ixgbe_setup_mac_link_82599()` only touches `LMS` and the KX4/KX/KR
/// support bits, and never grants KX4 or KR the NVM's `AUTOC` lacks.
#[kani::proof]
fn autoc_for_speed_touches_only_lms_and_support() {
    let cur = Autoc(kani::any());
    let orig = Autoc(kani::any());
    let a2: u32 = kani::any();
    let speed = LinkSpeeds(kani::any::<u32>() & 0xCAA);
    let (an, ss): (bool, bool) = (kani::any(), kani::any());
    let n = autoc_for_speed(cur, orig, a2, speed, an, ss);
    let touched = (0x7 << 13) | (1 << 31) | (1 << 30) | (1 << 16);
    assert_eq!(n.0 & !touched, cur.0 & !touched);
    if n.is_set(Autoc::KX4_SUPP) && !cur.is_set(Autoc::KX4_SUPP) {
        assert!(orig.is_set(Autoc::KX4_SUPP));
    }
    if n.is_set(Autoc::KR_SUPP) && !cur.is_set(Autoc::KR_SUPP) {
        assert!(orig.is_set(Autoc::KR_SUPP) && !ss);
    }
}

/// A single-speed set names its speed, and only single-speed sets do.
#[kani::proof]
fn link_speeds_single() {
    let s = LinkSpeeds(kani::any::<u32>() & 0xCAA);
    if let Some(sp) = s.single() {
        assert_eq!(s.0.count_ones(), 1);
        let back = match sp {
            Speed::M10 => LinkSpeeds::M10,
            Speed::M100 => LinkSpeeds::M100,
            Speed::M1000 => LinkSpeeds::G1,
            Speed::M2500 => LinkSpeeds::G2_5,
            Speed::M5000 => LinkSpeeds::G5,
            Speed::M10000 => LinkSpeeds::G10,
        };
        assert_eq!(back, s);
    } else {
        assert!(s.0.count_ones() != 1);
    }
}

// ---------------------------------------------------------------------------
// Management buses and semaphores
// ---------------------------------------------------------------------------

/// The `MSCA` command carries its fields, starts the cycle and uses the
/// clause-45 start code.
#[kani::proof]
fn msca_command_fields() {
    let op = u32::from(kani::any::<u8>() % 4);
    let (addr, dev, reg): (u8, u8, u16) = (kani::any(), kani::any(), kani::any());
    kani::assume(addr < 32 && dev < 32);
    let c = command(op, addr, dev, reg);
    assert_eq!(c.get(Msca::NP_ADDR), u32::from(reg));
    assert_eq!(c.get(Msca::DEV_TYPE), u32::from(dev));
    assert_eq!(c.get(Msca::PHY_ADDR), u32::from(addr));
    assert_eq!(c.get(Msca::OP_CODE), op);
    assert!(c.is_set(Msca::MDI_COMMAND));
    assert_eq!(c.get(Msca::ST_CODE), 0);
}

/// The semaphore masks: software never claims a firmware or hardware bit
/// (for any combination of the resources Linux names), and the X540's
/// host-interface bit has no firmware twin.
#[kani::proof]
fn swfw_masks_are_disjoint() {
    let named = gssr::EEP_SM
        | gssr::PHY0_SM
        | gssr::PHY1_SM
        | gssr::MAC_CSR_SM
        | gssr::SW_MNG_SM
        | gssr::I2C_MASK;
    let mask = kani::any::<u32>() & named;
    for kind in [crate::quirks::SemKind::Gssr, crate::quirks::SemKind::X540] {
        let m = masks(
            kind,
            mask & if kind == crate::quirks::SemKind::Gssr {
                0xF
            } else {
                u32::MAX
            },
        );
        assert_eq!(m.sw & m.fw, 0);
        assert_eq!(m.sw & m.hw, 0);
        assert_eq!(m.fw & gssr::REGSMP, 0);
    }
}

// ---------------------------------------------------------------------------
// Wire
// ---------------------------------------------------------------------------

/// The shadow-RAM read command round-trips for every offset and every
/// count one command carries.
#[kani::proof]
fn hostif_read_roundtrip() {
    let off: u16 = kani::any();
    let words: u16 = kani::any();
    kani::assume(words >= 1 && words <= MAX_READ_WORDS);
    assert_eq!(
        decode_read_shadow_ram(read_shadow_ram(off, words)),
        Some((off, words))
    );
}

/// The SFP classification: anything accepted is an SFP, a DA cable on an
/// SFP is always accepted, the type numbers are Linux's, and the
/// optional bytes are read exactly when the branch that needs them is
/// taken.
#[kani::proof]
fn sfp_classification_invariants() {
    let s = SffId {
        identifier: kani::any(),
        comp_10g: kani::any(),
        comp_1g: kani::any(),
        cable_tech: kani::any(),
        bitrate_nominal: kani::any(),
        cable_spec: kani::any(),
        sm_length_km: kani::any(),
        sm_length_100m: kani::any(),
        oui: [kani::any(), kani::any(), kani::any()],
    };
    let lan = kani::any::<u8>() & 1;
    let policy = SfpPolicy {
        allow_any: kani::any(),
        allow_unsupported: kani::any(),
    };
    let r = classify(&s, lan, policy);
    if let Ok(m) = r {
        assert_eq!(s.identifier, 3);
        let t = m.sfp_type();
        assert!(t == SFP_TYPE_UNKNOWN || (3..=18).contains(&t));
        if m.kind == Some(SfpKind::Bx10g) {
            assert!(wants_sm_length(&s));
        }
        if m.kind == Some(SfpKind::DaActLmt) {
            assert!(wants_cable_spec(&s));
        }
    }
    if s.identifier == 3 && s.cable_tech & 0x0C != 0 {
        assert!(r.is_ok());
    }
    assert!(!(wants_cable_spec(&s) && wants_sm_length(&s)));
}

/// `ixgbe_rx_checksum()`: a good verdict needs `L4CS` and no error, a bad
/// one an error bit.
#[kani::proof]
fn rx_checksum_verdict_sound() {
    let se = RxStatErr(kani::any());
    let pkt: u16 = kani::any();
    let q: bool = kani::any();
    match rx_checksum_verdict(se, pkt, q) {
        RxChecksum::Good => {
            assert!(se.is_set(RxStatErr::L4CS) && !se.is_set(RxStatErr::TCPE));
            assert!(!(se.is_set(RxStatErr::IPCS) && se.is_set(RxStatErr::IPE)));
        }
        RxChecksum::Bad => assert!(se.is_set(RxStatErr::TCPE) || se.is_set(RxStatErr::IPE)),
        RxChecksum::None => {}
    }
}

// ---------------------------------------------------------------------------
// Rings
// ---------------------------------------------------------------------------

/// `SRRCTL.BSIZEPKT` encodes exactly the 1 KiB multiples up to 127 KiB.
#[kani::proof]
fn bsizepkt_exact() {
    let len: u32 = kani::any();
    match bsizepkt(len) {
        Some(k) => assert!(k >= 1 && k <= 127 && k << 10 == len),
        None => assert!(len == 0 || len % 1024 != 0 || len > 127 * 1024),
    }
}

/// `TXD_USE_COUNT`: a segment needs `ceil(len / 16 KiB)` descriptors.
#[kani::proof]
fn descriptors_needed_is_ceiling() {
    let len: u32 = kani::any();
    let n = data_descriptors_needed(core::iter::once(Segment::new(BusAddr(0), len)));
    assert_eq!(n, len.div_ceil(MAX_DATA_PER_TXD));
    assert!(len == 0 || u64::from(n) * u64::from(MAX_DATA_PER_TXD) >= u64::from(len));
}

/// The split queue layouts are injective: no two queues share a doorbell
/// or an `SRRCTL`.
#[kani::proof]
fn queue_registers_injective() {
    let (a, b): (usize, usize) = (kani::any(), kani::any());
    kani::assume(a < 128 && b < 128 && a != b);
    assert_ne!(rdt(a).offset, rdt(b).offset);
    assert_ne!(tdt(a).offset, tdt(b).offset);
    assert_ne!(srrctl(a).offset, srrctl(b).offset);
    assert_ne!(rdt(a).offset, tdt(b).offset);
}
