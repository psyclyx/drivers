//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-e1000e`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust.

use crate::irq::{LatencyRange, eitr_value, update_itr};
use crate::mac::{FcMode, FlowControl, fc_watermark_regs, mc_hash, rar_words, resolve_fc};
use crate::nvm::{checksum_of, checksum_word, mac_from_rar};
use crate::phy::{Phy, PhyReg, advertisement_to_mii, m88_cable_length};
use crate::regs::{Rah, queue_reg, rdt, tdt};
use crate::tx::{Offload, Segment, descriptors_needed};
use crate::wire::rx::{
    RxErrors, RxExtStatus, RxExtWriteback, RxLegacyWriteback, RxStatus, rx_read_desc,
};
use crate::wire::tx::{
    ContextDesc, DataDesc, LegacyTxDesc, MAX_PAYLEN, TxCmd, TxDescKind, TxStatus, tx_desc_kind,
};
use hw::BusAddr;

/// Every legacy Tx descriptor field decodes to what was encoded.
#[kani::proof]
fn legacy_tx_desc_roundtrip() {
    let d = LegacyTxDesc {
        addr: kani::any(),
        length: kani::any(),
        cso: kani::any(),
        cmd: TxCmd(kani::any()),
        status: TxStatus(kani::any()),
        css: kani::any(),
        special: kani::any(),
    };
    assert_eq!(LegacyTxDesc::decode(&d.encode()), d);
}

/// Context descriptors round-trip for every 20-bit payload length, and
/// are classified as context descriptors when `DEXT` is set.
#[kani::proof]
fn context_desc_roundtrip() {
    let paylen: u32 = kani::any();
    kani::assume(paylen <= MAX_PAYLEN);
    let cmd: u8 = kani::any();
    let d = ContextDesc {
        ipcss: kani::any(),
        ipcso: kani::any(),
        ipcse: kani::any(),
        tucss: kani::any(),
        tucso: kani::any(),
        tucse: kani::any(),
        paylen,
        cmd: TxCmd(cmd),
        status: TxStatus(kani::any()),
        hdr_len: kani::any(),
        mss: kani::any(),
    };
    let b = d.encode();
    assert_eq!(ContextDesc::decode(&b), d);
    if cmd & 0x20 != 0 {
        assert_eq!(tx_desc_kind(&b), TxDescKind::Context);
    } else {
        assert_eq!(tx_desc_kind(&b), TxDescKind::Legacy);
    }
}

/// Data descriptors round-trip and always carry `DTYP` = 1.
#[kani::proof]
fn data_desc_roundtrip() {
    let cmd: u8 = kani::any();
    let d = DataDesc {
        addr: kani::any(),
        length: kani::any(),
        cmd: TxCmd(cmd),
        status: TxStatus(kani::any()),
        popts: kani::any(),
        special: kani::any(),
    };
    let b = d.encode();
    assert_eq!(DataDesc::decode(&b), d);
    if cmd & 0x20 != 0 {
        assert_eq!(tx_desc_kind(&b), TxDescKind::Data);
    }
}

/// Extended and legacy Rx write-backs round-trip; the read format clears
/// `DD` for every address.
#[kani::proof]
fn rx_desc_roundtrips() {
    let se: u32 = kani::any();
    let e = RxExtWriteback {
        mrq: kani::any(),
        rss: kani::any(),
        status_error: RxExtStatus(se),
        length: kani::any(),
        vlan: kani::any(),
    };
    assert_eq!(RxExtWriteback::decode(&e.encode()), e);
    assert_eq!(e.status_error.errors().0, (se >> 24) as u8);
    assert_eq!(e.status_error.status().0, se as u8);
    let l = RxLegacyWriteback {
        addr: kani::any(),
        length: kani::any(),
        csum: kani::any(),
        status: RxStatus(kani::any()),
        errors: RxErrors(kani::any()),
        vlan: kani::any(),
    };
    assert_eq!(RxLegacyWriteback::decode(&l.encode()), l);
    let addr: u64 = kani::any();
    let r = rx_read_desc(addr);
    assert!(
        !RxExtWriteback::decode(&r)
            .status_error
            .is_set(RxExtStatus::DD)
    );
    assert!(!RxLegacyWriteback::decode(&r).status.is_set(RxStatus::DD));
    assert_eq!(RxLegacyWriteback::decode(&r).addr, addr);
}

/// `e1000_hash_mc_addr()` always yields an index inside the MTA bit vector
/// for every address, filter type and legal register count.
#[kani::proof]
fn mc_hash_in_range() {
    let addr: [u8; 6] = kani::any();
    let filter: u32 = kani::any();
    kani::assume(filter <= 3);
    let count: u16 = kani::any();
    kani::assume(count == 32 || count == 128);
    let h = mc_hash(&addr, filter, count);
    assert!(h < u32::from(count) * 32);
    // Linux's worked example pins the algorithm.
    let a = [0x01u8, 0xAA, 0x00, 0x12, 0x34, 0x56];
    assert_eq!(mc_hash(&a, 0, 128), 0x563);
}

/// `RAL`/`RAH` carry the address bytes little-endian and `AV` is set iff
/// the address is non-zero; `mac_from_rar` inverts it.
#[kani::proof]
fn rar_words_roundtrip() {
    let addr: [u8; 6] = kani::any();
    let (lo, hi) = rar_words(&addr);
    assert_eq!(mac_from_rar(lo, hi.0), addr);
    let zero = addr == [0; 6];
    assert_eq!(hi.is_set(Rah::AV), !zero);
}

/// The NVM checksum word makes any image sum to `0xBABA`.
#[kani::proof]
#[kani::unwind(65)]
fn nvm_checksum_word_completes_image() {
    let mut words: [u16; 64] = kani::any();
    words[63] = checksum_word(&words[..63]);
    assert_eq!(checksum_of(&words), 0xBABA);
}

/// The IEEE pause resolution: full flow control only when both ends
/// advertise PAUSE; never Tx-only when we advertise PAUSE; `None` when the
/// partner advertises nothing.
#[kani::proof]
fn fc_resolution_properties() {
    let lp: bool = kani::any();
    let la: bool = kani::any();
    let pp: bool = kani::any();
    let pa: bool = kani::any();
    let req = if kani::any() {
        FcMode::Full
    } else {
        FcMode::RxPause
    };
    let m = resolve_fc(lp, la, pp, pa, req);
    if m == FcMode::Full {
        assert!(lp && pp && req == FcMode::Full);
    }
    if m == FcMode::TxPause {
        assert!(!lp);
    }
    if !pp && !pa {
        assert_eq!(m, FcMode::None);
    }
    let fc = FlowControl {
        current_mode: m,
        high_water: kani::any(),
        low_water: kani::any(),
        send_xon: kani::any(),
        ..FlowControl::default()
    };
    let (l, h) = fc_watermark_regs(&fc);
    if !m.tx_pause() {
        assert_eq!((l, h), (0, 0));
    } else {
        assert_eq!(h, fc.high_water);
    }
}

/// `e1000_update_itr()` only ever returns one of the three ranges and is
/// the identity when no packets were seen.
#[kani::proof]
fn update_itr_total() {
    let cur = match kani::any::<u8>() % 3 {
        0 => LatencyRange::Lowest,
        1 => LatencyRange::Low,
        _ => LatencyRange::Bulk,
    };
    let packets: u32 = kani::any();
    let bytes: u32 = kani::any();
    let next = update_itr(cur, packets, bytes);
    if packets == 0 {
        assert_eq!(next, cur);
    }
    let _ = next.ints_per_sec();
    let itr: u32 = kani::any();
    kani::assume(itr == 0 || (itr >= 100 && itr <= 100_000));
    let v = eitr_value(itr);
    if itr == 0 {
        assert_eq!(v, 0);
    } else {
        assert!(v >= 39 && v <= 39062);
    }
}

/// Queue register offsets: queues 0..4 are 0x100 apart, `RDT`/`TDT` differ
/// from their bases by 0x18, and no Rx queue register aliases a Tx one.
#[kani::proof]
fn queue_register_layout() {
    let n: usize = kani::any();
    kani::assume(n < 8);
    assert_eq!(rdt(n).offset, queue_reg(0x02818, 0x0C018, n));
    assert_eq!(tdt(n).offset, queue_reg(0x03818, 0x0E018, n));
    assert_ne!(rdt(n).offset, tdt(n).offset);
    assert_eq!(rdt(n).offset % 4, 0);
    if n < 4 {
        assert_eq!(rdt(n).offset, 0x02818 + n * 0x100);
    }
}

/// PHY register packing: page and register number are recovered from any
/// `PHY_REG(page, reg)` with `reg < 32`, and from `BM_PHY_REG` up to 255.
#[kani::proof]
fn phy_reg_packing() {
    let page: u16 = kani::any();
    let reg: u32 = kani::any();
    kani::assume(reg < 256);
    let r = PhyReg::new(page, reg);
    assert_eq!(r.page(), page);
    assert_eq!(u32::from(r.num()), reg);
    assert_eq!(u32::from(r.mdic_reg()), reg & 0x1F);
    let addr = Phy::bm_page_addr(page, reg);
    assert!(addr == 1 || addr == 2);
    let adv: u16 = kani::any();
    let mii = advertisement_to_mii(adv);
    assert_eq!(mii & !0x01E0, 0);
    let idx: usize = kani::any();
    kani::assume(idx < 8);
    assert_eq!(m88_cable_length(idx).is_some(), idx < 6);
}

/// `e1000_xmit_frame()`'s descriptor count equals the context slot (if
/// any) plus one plus the per-segment chunk counts, for any two segments
/// and each of the FIFO limits a part can have (symbolic divisors are out
/// of CBMC's reach; these are the values `tx_fifo_limit` produces for the
/// 4 KiB, 8 KiB, 20 KiB and capped Tx packet buffers, plus the floor).
#[kani::proof]
fn descriptors_needed_is_sum_of_chunks() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let max: u32 = match kani::any::<u8>() % 5 {
        0 => 1,
        1 => (4 << 10) - 96,
        2 => (8 << 10) - 96,
        3 => (20 << 10) - 96,
        _ => 24 << 10,
    };
    kani::assume(a <= 1 << 16 && b <= 1 << 16);
    let segs = [Segment::new(BusAddr(0), a), Segment::new(BusAddr(0), b)];
    let n = descriptors_needed(segs.iter().copied(), Offload::None, max);
    assert_eq!(n, 1 + a.div_ceil(max) + b.div_ceil(max));
    let m = descriptors_needed(
        segs.iter().copied(),
        Offload::Checksum {
            start: 0,
            offset: 0,
            tcp: false,
        },
        max,
    );
    assert_eq!(m, n + 1);
}

/// Every MAC type's row is the one at its index, so `Chip::of` never
/// returns another chip's behaviour, for all 20 MAC types.
#[kani::proof]
fn chip_rows_are_indexed_by_mac_type() {
    let i: usize = kani::any();
    kani::assume(i < crate::chip::CHIPS.len());
    let row = crate::chip::CHIPS[i];
    assert_eq!(row.mac as usize, i);
    assert_eq!(crate::chip::Chip::of(row.mac), row);
}

/// The rows are internally consistent for every MAC type: the 82571-only
/// columns never appear on an ICH part and vice versa, the ECC cause bit
/// only exists on PCH-LPT and later, and the receive-address table fits
/// the register block.
#[kani::proof]
fn chip_rows_are_consistent() {
    use crate::chip::{CHIPS, NvmPath, SmbiInit};
    use crate::quirks::{Family, MacType};
    let i: usize = kani::any();
    kani::assume(i < CHIPS.len());
    let c = CHIPS[i];
    if c.family == Family::Ich8lan {
        assert_eq!(c.nvm_path, NvmPath::IchFlash);
        assert_eq!(c.smbi_init, SmbiInit::None);
        assert!(!c.nvm_grant && !c.laa_copy);
        // e1000_initialize_hw_bits_ich8lan(): bits 23, 24, 26, 27 always,
        // 28 and 29 exactly on the parts with the ICH8 errata.
        let base = (1 << 23) | (1 << 24) | (1 << 26) | (1 << 27);
        let ich8 = (1 << 28) | (1 << 29);
        assert_eq!(c.tarc0_init & !ich8, base);
        assert_eq!(c.tarc0_init & ich8 != 0, c.fifo_corruption);
        assert_eq!(c.mta_regs, 32);
    } else {
        assert_eq!(c.nvm_path, NvmPath::Eerd);
        assert!(!c.icr_ecc);
        // The ICH/PCH-only columns are off on the 82571 family.
        assert!(
            !c.pch_phy.any()
                && !c.gates_phy_config
                && !c.kmrn_lock_loss
                && !c.gig_downshift
                && !c.fifo_corruption
                && !c.no_snoop_inverted
                && !c.bank_in_eecd
                && !c.crc_offset_noise
                && !c.tx_pause_hang
                && !c.k1_off_workaround
                && !c.tx_corruption_errata
                && !c.accept_uninit_checksum
        );
    }
    assert_eq!(c.icr_ecc, c.mac >= MacType::PchLpt);
    assert!(
        c.rar_entries as usize <= crate::regs::PCH_LPT_RAR_ENTRIES.max(crate::regs::RAR_ENTRIES)
    );
    assert!(c.mdic_retries <= 2);
    // The 82579 facts go together; the ICH8 errata go together.
    assert_eq!(c.gates_phy_config, c.pch_phy == crate::chip::PchPhy::Lv);
    assert_eq!(c.mdic_gap, c.gates_phy_config);
    assert_eq!(c.kmrn_lock_loss, c.gig_downshift);
    assert_eq!(c.fifo_corruption, c.no_snoop_inverted);
    assert!(!c.fifo_corruption || c.bank_in_eecd);
    assert_eq!(c.msix_ack_dis, c.mac == MacType::I82574);
}

/// Every family's statistics plan is Linux's: collision counters from the
/// PHY exactly on PCH (`FLAG2_HAS_PHY_STATS`), `PBECCSTS` exactly from
/// PCH-LPT on, the ICH clear list on every ICH/PCH part.
#[kani::proof]
fn stats_plans_follow_the_family() {
    use crate::chip::CHIPS;
    use crate::quirks::{Family, MacType};
    use crate::stats::Collisions;
    let i: usize = kani::any();
    kani::assume(i < CHIPS.len());
    let c = CHIPS[i];
    let p = c.stats.plan();
    assert_eq!(
        matches!(p.collisions, Collisions::Phy(_)),
        c.mac >= MacType::Pchlan
    );
    assert_eq!(p.ecc, c.mac >= MacType::PchLpt);
    assert_eq!(
        p.clear_extra.len() == crate::regs::stats::EXTRA_ICH8LAN.len(),
        c.family == Family::Ich8lan
    );
}

/// One `PBECCSTS` reading adds its low byte to the correctable count and
/// its second byte to the uncorrectable one, for every register value.
#[kani::proof]
fn ecc_counts_split_pbeccsts() {
    use crate::stats::EccErrors;
    let (c, u, v): (u64, u64, u32) = (kani::any(), kani::any(), kani::any());
    kani::assume(c < 1 << 62 && u < 1 << 62);
    let e = EccErrors {
        corrected: c,
        uncorrected: u,
    }
    .add(v);
    assert_eq!(e.corrected - c, u64::from(v & 0xFF));
    assert_eq!(e.uncorrected - u, u64::from((v >> 8) & 0xFF));
}

/// The watchdog's deltas recover what an update added to the totals, for
/// every total (including across the 64-bit wrap) and every 32-bit count.
#[kani::proof]
fn deltas_recover_what_an_update_added() {
    use crate::stats::{Deltas, HwStats};
    let old = HwStats {
        colc: kani::any(),
        tpt: kani::any(),
        gorc: kani::any(),
        gotc: kani::any(),
        ..HwStats::default()
    };
    let add: [u32; 4] = kani::any();
    let new = HwStats {
        colc: old.colc.wrapping_add(u64::from(add[0])),
        tpt: old.tpt.wrapping_add(u64::from(add[1])),
        gorc: old.gorc.wrapping_add(u64::from(add[2])),
        gotc: old.gotc.wrapping_add(u64::from(add[3])),
        ..old
    };
    let d = Deltas::between(&old, &new);
    assert_eq!([d.collisions, d.tx_packets, d.gorc, d.gotc], add);
}
