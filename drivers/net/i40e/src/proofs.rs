//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p i40e`. Each harness states a property over every
//! input of the given width; the proptests beside the code sample the
//! same properties.

use crate::hmc::{
    DIRECT_BP_SIZE, HmcSizes, align_l2obj_base, layout, sd_cmd, sd_count, sd_data_low,
};
use crate::irq::{decide, rqctl, tqctl};
use crate::nvm::{SR_SW_CHECKSUM_WORD, checksum_skips};
use crate::regs::{Icr0, QUEUE_END_OF_LIST, Qint, SdDataLow};
use crate::tx::{MAX_DATA_PER_TXD, split_segment};
use crate::wire::aq::{AqRc, DESC_SIZE, Desc};
use crate::wire::cmd::{
    LinkSpeed, SR_SECTOR_WORDS, nvm_chunk, nvm_read_ok, queue_count_order, tc_qmap, tc_qmap_decode,
};
use crate::wire::hmc::{
    RXQ_CTX_LEN, RXQ_FIELDS, RxqContext, TXQ_CTX_LEN, TXQ_FIELDS, field_mask, get_bits, set_bits,
    table_is_disjoint,
};
use crate::wire::rx::{RxError, RxStatus, RxWriteback};
use crate::wire::tx::{TxContext, TxData};

// ---------------------------------------------------------------------------
// HMC context bit strings
// ---------------------------------------------------------------------------

/// `set_bits` writes exactly the field: reading it back gives the value
/// cut to its width, and every bit outside the field is unchanged.
#[kani::proof]
#[kani::unwind(10)]
fn set_bits_writes_exactly_the_field() {
    let mut buf: [u8; 16] = kani::any();
    let before = buf;
    let lsb: u32 = kani::any();
    let width: u32 = kani::any();
    let v: u64 = kani::any();
    kani::assume(lsb < 64 && width >= 1 && width <= 64);
    set_bits(&mut buf, lsb, width, v);
    assert!(get_bits(&buf, lsb, width) == v & field_mask(width));
    let other: u32 = kani::any();
    kani::assume(other < 128 && (other < lsb || other >= lsb + width));
    assert!(get_bits(&buf, other, 1) == get_bits(&before, other, 1));
}

/// Linux's context tables never overlap and fit their objects.
#[kani::proof]
#[kani::unwind(25)]
fn context_tables_are_disjoint() {
    assert!(table_is_disjoint(&TXQ_FIELDS, TXQ_CTX_LEN));
    assert!(table_is_disjoint(&RXQ_FIELDS, RXQ_CTX_LEN));
}

/// An Rx context's ring fields round-trip through the bit string for
/// every value (cut to their widths).
#[kani::proof]
#[kani::unwind(22)]
fn rx_context_ring_fields_round_trip() {
    let c = RxqContext {
        base: kani::any(),
        qlen: kani::any(),
        dbuff: kani::any(),
        rxmax: kani::any(),
        crcstrip: kani::any(),
        prefena: kani::any(),
        ..RxqContext::default()
    };
    let d = RxqContext::decode(&c.encode());
    assert!(d.base == c.base & field_mask(57));
    assert!(d.qlen == c.qlen & 0x1FFF);
    assert!(d.dbuff == c.dbuff & 0x7F);
    assert!(d.rxmax == c.rxmax & 0x3FFF);
    assert!(d.crcstrip == c.crcstrip && d.prefena == c.prefena);
    assert!(d.head == 0 && d.hbuff == 0 && !d.dsize);
}

// ---------------------------------------------------------------------------
// HMC layout and segment descriptors
// ---------------------------------------------------------------------------

/// For every queue count the HMC allows, the Rx contexts start 512-byte
/// aligned after the Tx contexts and both fit the FPM size, which the
/// segment descriptors cover.
#[kani::proof]
fn hmc_objects_fit_and_never_overlap() {
    let s = HmcSizes {
        lan_qmax: 1536,
        tx_obj_exp: 7,
        rx_obj_exp: 5,
        fcoe_max: 0,
        fcoe_ddp_obj_exp: 6,
        fcoe_fmax: 0,
        fcoe_f_obj_exp: 6,
    };
    let (txq, rxq): (u32, u32) = (kani::any(), kani::any());
    kani::assume(txq <= 1536 && rxq <= 1536);
    let l = layout(&s, txq, rxq).unwrap();
    assert!(l.rx.base >= u64::from(txq) * 128);
    assert!(l.rx.base % 512 == 0);
    assert!(l.rx.base + u64::from(rxq) * 32 <= l.fpm_size);
    assert!(u64::from(sd_count(l.fpm_size)) * DIRECT_BP_SIZE >= l.fpm_size);
    let x: u64 = kani::any();
    kani::assume(x < 1 << 40);
    let a = align_l2obj_base(x);
    assert!(a >= x && a - x < 512 && a % 512 == 0);
}

/// A direct segment descriptor carries the page address, valid, direct
/// and 512 backing pages, whatever the page.
#[kani::proof]
fn sd_entries_carry_their_fields() {
    let pa: u64 = kani::any();
    kani::assume(pa % 4096 == 0);
    let lo = sd_data_low(pa);
    assert!(lo.get(SdDataLow::PMSDVALID) == 1 && lo.get(SdDataLow::PMSDTYPE) == 1);
    assert!(lo.get(SdDataLow::PMSDBPCOUNT) == 512);
    assert!(lo.get(SdDataLow::PMSDDATALOW) == (pa as u32) >> 12);
    let idx: u32 = kani::any();
    kani::assume(idx < 4096);
    assert!(sd_cmd(idx).0 == idx | 1 << 31);
}

// ---------------------------------------------------------------------------
// Admin Queue
// ---------------------------------------------------------------------------

/// Every 32-byte descriptor decodes and re-encodes to itself.
#[kani::proof]
fn aq_descriptors_round_trip() {
    let raw: [u8; DESC_SIZE] = kani::any();
    assert!(Desc::decode(&raw).encode() == raw);
}

/// Return codes round-trip on their low byte, and the firmware-internal
/// high byte never changes the verdict.
#[kani::proof]
fn aq_return_codes_strip_the_high_byte() {
    let r: u16 = kani::any();
    let rc = AqRc::from_retval(r);
    assert!(rc.code() == r as u8);
    assert!(AqRc::from_retval(r & 0xFF) == rc);
}

/// An indirect buffer address lands in `params[8..16]` and reads back.
#[kani::proof]
fn aq_buffer_addresses_round_trip() {
    let a: u64 = kani::any();
    let op: u16 = kani::any();
    let len: u16 = kani::any();
    let d = Desc::indirect(op, len, kani::any()).with_addr(a);
    assert!(d.addr() == a && d.opcode == op && d.datalen == len);
    assert!(d.flags.0 & (1 << 12) != 0);
    assert!((d.flags.0 & (1 << 9) != 0) == (len > 512));
}

// ---------------------------------------------------------------------------
// NVM
// ---------------------------------------------------------------------------

/// `i40e_read_nvm_buffer_aq()`'s pieces: at least one word, at most what
/// is left, never across a sector.
#[kani::proof]
fn nvm_chunks_stay_in_one_sector() {
    let off: u32 = kani::any();
    let left: u32 = kani::any();
    kani::assume(off < 1 << 20 && left >= 1 && left < 1 << 20);
    let n = nvm_chunk(off, left);
    assert!(n >= 1 && n <= left && n <= SR_SECTOR_WORDS);
    assert!(nvm_read_ok(off, n, u32::MAX));
}

/// The checksum never sums its own word.
#[kani::proof]
fn checksum_skips_its_word() {
    let (vpd, alt): (u16, u16) = (kani::any(), kani::any());
    assert!(checksum_skips(u32::from(SR_SW_CHECKSUM_WORD), vpd, alt));
    let i: u32 = kani::any();
    kani::assume(i < u32::from(vpd) || i >= u32::from(vpd) + 512);
    kani::assume(i < u32::from(alt) || i >= u32::from(alt) + 512);
    kani::assume(i != u32::from(SR_SW_CHECKSUM_WORD));
    assert!(!checksum_skips(i, vpd, alt));
}

// ---------------------------------------------------------------------------
// VSI queue map
// ---------------------------------------------------------------------------

/// `i40e_vsi_setup_queue_map()`'s power of two covers the queues and is
/// the least that does; the TC word decodes to it.
#[kani::proof]
#[kani::unwind(14)]
fn queue_map_order_is_the_ceiling_log() {
    let q: u16 = kani::any();
    kani::assume(q >= 1 && q <= 2048);
    let p = queue_count_order(q);
    assert!(1u32 << p >= u32::from(q));
    assert!(p == 0 || 1u32 << (p - 1) < u32::from(q));
    let off: u16 = kani::any();
    kani::assume(off < 512);
    let (o, n) = tc_qmap_decode(tc_qmap(off, q));
    assert!(o == off && u32::from(n) == 1u32 << p);
}

// ---------------------------------------------------------------------------
// LAN descriptors
// ---------------------------------------------------------------------------

/// Data descriptors round-trip for every field value within its width.
#[kani::proof]
fn tx_data_descriptors_round_trip() {
    let d = TxData {
        addr: kani::any(),
        cmd: kani::any::<u16>() & 0x3FF,
        offset: kani::any::<u32>() & 0x3_FFFF,
        size: kani::any::<u16>() & 0x3FFF,
        l2tag1: kani::any(),
    };
    assert!(TxData::decode(&d.encode()) == Some(d));
    assert!(TxContext::decode(&d.encode()).is_none());
}

/// Context descriptors round-trip and are never mistaken for data.
#[kani::proof]
fn tx_context_descriptors_round_trip() {
    let c = TxContext {
        tunneling: kani::any(),
        l2tag2: kani::any(),
        cmd: kani::any::<u16>() & 0x7F,
        tso_len: kani::any::<u32>() & 0x3_FFFF,
        mss: kani::any::<u16>() & 0x3FFF,
    };
    assert!(TxContext::decode(&c.encode()) == Some(c));
    assert!(TxData::decode(&c.encode()).is_none());
}

/// Rx write-backs round-trip, and a read-format descriptor never shows
/// `DD` (its `hdr_addr` is zero).
#[kani::proof]
fn rx_writebacks_round_trip() {
    let w = RxWriteback {
        l2tag1: kani::any(),
        rss: kani::any(),
        status: RxStatus(kani::any::<u32>() & 0x7_FFFF),
        error: RxError(kani::any()),
        ptype: kani::any(),
        length: kani::any::<u16>() & 0x3FFF,
    };
    assert!(RxWriteback::decode(&w.encode()) == w);
    let r = crate::wire::rx::read_desc(kani::any());
    assert!(!RxWriteback::decode(&r).status.is_set(RxStatus::DD));
}

/// `i40e_tx_map()`'s split covers the segment exactly in descriptors of
/// at most 16 KiB - 1, for every address and length up to 64 KiB.
#[kani::proof]
#[kani::unwind(8)]
fn tx_split_covers_the_segment() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    kani::assume(len >= 1 && len <= 1 << 16);
    let mut sum = 0u32;
    let mut next = 0u32;
    let mut ok = true;
    let n = split_segment(addr, len, |at, s| {
        ok &= at == next && s >= 1 && s <= MAX_DATA_PER_TXD;
        next = at + s;
        sum += s;
    });
    assert!(ok && sum == len && n >= 1 && n <= 6);
}

/// Link speeds round-trip; a byte that is not one speed decodes to none.
#[kani::proof]
fn link_speeds_round_trip() {
    let b: u8 = kani::any();
    match LinkSpeed::from_aq(b) {
        Some(s) => assert!(s.to_aq() == b && b.count_ones() == 1),
        None => assert!(b.count_ones() != 1),
    }
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

/// `i40e_intr()`'s write-back only ever masks causes, leaves the enables
/// alone when the event bit is clear, and masks every cause it defers.
#[kani::proof]
fn icr0_decision_only_masks() {
    let icr: u32 = kani::any();
    let ena: u32 = kani::any();
    let (irq, out) = decide(Icr0(icr), Icr0(ena));
    assert!(out.0 & !ena == 0);
    if icr & 1 == 0 {
        assert!(out.0 == ena && !irq.asserted);
    } else {
        assert!(irq.asserted);
        if irq.adminq {
            assert!(out.0 & (1 << 30) == 0);
        }
    }
}

/// A queue cause names its vector and the next cause, and the Tx cause
/// ends the list.
#[kani::proof]
fn queue_causes_encode_their_list() {
    let v: u32 = kani::any();
    let q: u32 = kani::any();
    kani::assume(v < 256 && q < 2048);
    let r = rqctl(v, q);
    assert!(r.get(Qint::MSIX_INDX) == v && r.get(Qint::NEXTQ_INDX) == q);
    assert!(r.get(Qint::NEXTQ_TYPE) == 1 && r.is_set(Qint::CAUSE_ENA));
    let t = tqctl(v, None);
    assert!(t.get(Qint::NEXTQ_INDX) == QUEUE_END_OF_LIST && t.get(Qint::ITR_INDX) == 1);
}

// ---------------------------------------------------------------------------
// MAC/VLAN filters, promiscuous modes, RSS
// ---------------------------------------------------------------------------

/// An add element names the filter it was built for, starts unanswered,
/// and survives the wire; any 16 bytes decode and re-encode with only the
/// reserved bytes cleared.
#[kani::proof]
fn macvlan_add_elements_round_trip() {
    use crate::wire::filter::{AddElem, MacVlan};
    let addr: [u8; 6] = kani::any();
    let vlan: Option<u16> = kani::any();
    kani::assume(vlan.is_none_or(|v| v < 4096));
    let f = MacVlan {
        addr: eth::MacAddr(addr),
        vlan,
    };
    let e = AddElem::for_filter(f);
    assert!(e.filter() == f);
    assert!(!e.added());
    assert!(AddElem::decode(&e.encode()) == e);
    let raw: [u8; 16] = kani::any();
    let back = AddElem::decode(&raw).encode();
    assert!(back[..13] == raw[..13]);
    assert!(back[13] == 0 && back[14] == 0 && back[15] == 0);
}

/// A remove element names its filter and survives the wire.
#[kani::proof]
fn macvlan_remove_elements_round_trip() {
    use crate::wire::filter::{MacVlan, RemoveElem};
    let addr: [u8; 6] = kani::any();
    let vlan: Option<u16> = kani::any();
    kani::assume(vlan.is_none_or(|v| v < 4096));
    let f = MacVlan {
        addr: eth::MacAddr(addr),
        vlan,
    };
    let mut e = RemoveElem::for_filter(f);
    assert!(e.filter() == f);
    e.error_code = kani::any();
    assert!(RemoveElem::decode(&e.encode()) == e);
}

/// Every batch a 4 KiB buffer allows carries its count and VSI.
#[kani::proof]
fn macvlan_descriptors_carry_count_and_seid() {
    use crate::wire::filter::{ELEM_SIZE, add_macvlan, batch_len, macvlan_target};
    let seid: u16 = kani::any();
    let count: u16 = kani::any();
    kani::assume(seid < 0x8000 && count >= 1 && count <= batch_len(4096));
    let d = add_macvlan(seid, count);
    assert!(macvlan_target(&d) == (count, Some(seid)));
    assert!(usize::from(d.datalen) == usize::from(count) * ELEM_SIZE);
}

/// A promiscuous-mode command changes exactly its valid bits, and its
/// descriptor round-trips.
#[kani::proof]
fn promisc_commands_change_only_their_valid_bits() {
    use crate::wire::filter::PromiscModes;
    let p = PromiscModes {
        flags: kani::any(),
        valid: kani::any(),
        seid: kani::any(),
        vlan: kani::any(),
    };
    kani::assume(p.vlan.is_none_or(|v| v < 4096));
    assert!(PromiscModes::decode(&p.encode()) == p);
    let cur: u16 = kani::any();
    let n = p.apply(cur);
    assert!(n & !p.valid == cur & !p.valid);
    assert!(n & p.valid == p.flags & p.valid);
}

/// `i40e_fill_rss_lut()` names only queues of the spread.
#[kani::proof]
fn rss_lut_entries_stay_in_the_spread() {
    use crate::wire::rss::fill_rss_lut;
    let i: u16 = kani::any();
    let size: u16 = kani::any();
    kani::assume(size >= 1 && size <= 256);
    let e = fill_rss_lut(i, size);
    assert!(u16::from(e) < size);
    assert!(u16::from(e) == i % size);
}

/// The RSS queue count never exceeds the queues, the function's queues,
/// or what the table's entry width can name.
#[kani::proof]
fn rss_size_is_bounded() {
    use crate::wire::rss::rss_size;
    let w: u32 = kani::any();
    let tx: u32 = kani::any();
    let qp: u16 = kani::any();
    kani::assume(w < 32 && qp >= 1 && qp <= 64);
    let n = rss_size(w, tx, qp);
    assert!(n <= qp);
    assert!(u32::from(n) <= tx);
    if w < 16 {
        assert!(u32::from(n) <= 1 << w);
    }
}

/// The table-size choice touches only `HASHLUTSIZE`.
#[kani::proof]
fn ctl0_table_size_touches_one_bit() {
    use crate::wire::rss::ctl0_lut_size;
    let ctl: u32 = kani::any();
    let size: u32 = kani::any();
    let n = ctl0_lut_size(ctl, size);
    assert!(n & !(1 << 16) == ctl & !(1 << 16));
    assert!((n & (1 << 16) != 0) == (size == 512));
}
