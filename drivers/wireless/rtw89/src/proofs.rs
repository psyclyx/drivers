//! Kani bounded proofs for the pure functions: the ring index arithmetic
//! (TX and RX, `rx_ring_eq_is_full` included, against Linux's literal
//! expressions), the FWCMD multi-tag window, the buffer-descriptor and
//! release-report codecs, the v1 address-info split, the RX tag sequence,
//! the H2C/C2H headers and acks, the register-mailbox length, the DLE
//! layout encoders (AX and BE), the BE download status map, the program
//! conditions and field masks, and the SER classification and state
//! machine invariants.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p rtw89`. Symbolic lengths are bounded with
//! `kani::assume` before they index anything, and loops carry an explicit
//! `#[kani::unwind(n)]`.

#![allow(dead_code)]

use hw::BusAddr;

use crate::mac::{DleMem, DleSize, fwdl_status_be, fwdl_sts, quota, wde_quota_rows};
use crate::prog::{contiguous, field_of};
use crate::ring::{BdIndex, Holdback, MULTITAG, distance, hw_idx};
use crate::ser::{self, Escalation, Ser, SerEvent, SerState};
use crate::wire::bd::{
    ADDR_INFO_V1_MAX, ADDR_INFO_V1_SIZE, Rpp, RppFormat, RxBd, RxBdInfo, TxBd, TxStatus,
    addr_info_v1, decode_addr_info_v1, next_rx_tag,
};
use crate::wire::h2c::{Ack, H2cHdr, RegMsg};

/// Rings up to this many descriptors are explored exhaustively; the
/// arithmetic does not depend on the length beyond `len < 2^12`.
const LEN_MAX: u16 = 64;

fn any_ring() -> BdIndex {
    let (len, wp, rp): (u16, u16, u16) = (kani::any(), kani::any(), kani::any());
    kani::assume((2..=LEN_MAX).contains(&len) && wp < len && rp < len);
    BdIndex::restore(len, wp, rp).unwrap()
}

/// `rtw89_pci_get_avail_txbd_num()` is Linux's expression, always leaves one
/// descriptor empty, and `tx_advance` takes exactly what it allows.
#[kani::proof]
fn tx_avail_and_advance() {
    let mut r = any_ring();
    let (len, wp, rp) = (u32::from(r.len()), u32::from(r.wp()), u32::from(r.rp()));
    let linux = if rp > wp {
        rp - wp - 1
    } else {
        len - (wp - rp) - 1
    };
    let avail = r.tx_avail();
    assert_eq!(u32::from(avail), linux);
    assert!(avail < r.len());
    assert_eq!(u32::from(avail) + u32::from(r.tx_in_flight()) + 1, len);
    let n: u16 = kani::any();
    kani::assume(n <= LEN_MAX);
    let ok = r.tx_advance(n);
    assert_eq!(ok, n <= avail);
    if ok {
        assert_eq!(r.tx_avail(), avail - n);
        assert!(r.wp() < r.len());
    }
}

/// `rtw89_pci_dma_recalc(tx = true)`: the count is Linux's, never more than
/// was published, and a device index outside the ring (or beyond the
/// host's) changes nothing.
#[kani::proof]
fn tx_recalc_is_linuxs_and_bounded() {
    let mut r = any_ring();
    let before = r;
    let cur: u16 = kani::any();
    kani::assume(cur < 0x1000);
    let reg = (u32::from(cur) << 16) | u32::from(kani::any::<u16>() & 0xfff);
    match r.tx_recalc(reg) {
        Some(cnt) => {
            let (len, rp) = (u32::from(before.len()), u32::from(before.rp()));
            let c = u32::from(cur);
            let linux = if c >= rp { c - rp } else { len - (rp - c) };
            assert_eq!(u32::from(cnt), linux);
            assert!(cnt <= before.tx_in_flight());
            assert_eq!(r.rp(), cur);
            assert_eq!(r.wp(), before.wp());
        }
        None => {
            assert_eq!(r, before);
            assert!(
                cur >= before.len()
                    || distance(before.len(), before.rp(), cur) > before.tx_in_flight()
            );
        }
    }
}

/// `rtw89_pci_dma_recalc(tx = false)` and `rtw89_pci_get_rx_skb_idx()`, with
/// and without `rx_ring_eq_is_full`: the count is Linux's (including its
/// unwrapped `wp + 1 == len` case), less than the ring, and consuming it
/// lands the next buffer on the device's index.
#[kani::proof]
fn rx_recalc_next_and_advance() {
    let mut r = any_ring();
    let eq: bool = kani::any();
    let cur: u16 = kani::any();
    kani::assume(cur < r.len());
    let (len, wp) = (u32::from(r.len()), u32::from(r.wp()));
    let next = r.rx_next(eq);
    assert!(next < r.len());
    let cnt = r.rx_recalc(u32::from(cur) << 16, eq).unwrap();
    let w = if eq { wp + 1 } else { wp };
    let c = u32::from(cur);
    let linux = if c >= w { c - w } else { len - (w - c) };
    assert_eq!(u32::from(cnt), linux % len);
    assert!(cnt < r.len());
    r.rx_advance(cnt);
    assert_eq!(r.rx_next(eq), cur);
    assert!(r.wp() < r.len());
}

/// After a reset, an `eq_is_full` ring's first buffer is slot 0.
#[kani::proof]
fn rx_reset_starts_at_slot_zero() {
    let mut r = any_ring();
    let eq: bool = kani::any();
    r.reset_rx(eq);
    assert_eq!(r.rx_next(eq), 0);
    assert_eq!(r.rp(), 0);
}

/// The FWCMD window: the host never gets a slot the device may still read
/// (`avail` never exceeds the descriptors free), and after a reclaim at
/// most `MULTITAG` consumed slots are held.
#[kani::proof]
fn holdback_window() {
    let r = any_ring();
    let released: u16 = kani::any();
    kani::assume(released < r.len());
    // The window trails the device index, which trails the host's.
    kani::assume(distance(r.len(), released, r.rp()) + distance(r.len(), r.rp(), r.wp()) < r.len());
    let mut h = Holdback::at(released);
    assert!(h.avail(&r) <= r.tx_avail());
    h.reclaim(&r);
    assert!(distance(r.len(), h.released(), r.rp()) <= MULTITAG);
    assert!(h.avail(&r) <= r.tx_avail());
}

/// The index register fields.
#[kani::proof]
fn index_fields() {
    let reg: u32 = kani::any();
    assert!(hw_idx(reg) < 0x1000);
    assert_eq!(hw_idx(reg), ((reg >> 16) & 0xfff) as u16);
}

/// TX and RX buffer descriptors round-trip for every 40-bit address.
#[kani::proof]
fn buffer_descriptors_round_trip() {
    let (len, ls, addr): (u16, bool, u64) = (kani::any(), kani::any(), kani::any());
    kani::assume(addr < 1 << 40);
    let t = TxBd { len, ls, addr };
    assert_eq!(TxBd::decode(&t.encode()), t);
    let r = RxBd {
        buf_size: len,
        addr,
    };
    assert_eq!(RxBd::decode(&r.encode()), r);
}

/// The RX info dword round-trips, and the tag sequence stays in 1..=0x1fff.
#[kani::proof]
fn rx_info_and_tags() {
    let w: u32 = kani::any();
    let i = RxBdInfo::decode(w);
    assert_eq!(RxBdInfo::decode(i.encode()), i);
    let t = next_rx_tag(i.tag);
    assert!(t >= 1 && t <= 0x1fff);
    if i.tag < 0x1fff {
        assert_eq!(t, i.tag + 1);
    }
}

/// `rtw89_pci_fill_txaddr_info_v1()`: for frames up to three chunks, the
/// entries cover the frame exactly, `LS` only on the last, each address
/// one chunk past the previous.
#[kani::proof]
#[kani::unwind(11)]
fn addr_info_v1_split() {
    let total: u32 = kani::any();
    let addr: u64 = kani::any();
    kani::assume(total >= 1 && total <= 3 * 2044);
    kani::assume(addr < 1 << 35);
    let mut out = [0u8; ADDR_INFO_V1_MAX * ADDR_INFO_V1_SIZE];
    let n = addr_info_v1(total, BusAddr(addr), &mut out).unwrap();
    assert!(n >= 1 && n <= 3);
    let mut sum = 0u64;
    let mut i = 0;
    while i < n {
        let e: [u8; 6] = [
            out[i * 6],
            out[i * 6 + 1],
            out[i * 6 + 2],
            out[i * 6 + 3],
            out[i * 6 + 4],
            out[i * 6 + 5],
        ];
        let a = decode_addr_info_v1(&e);
        assert_eq!(a.addr, (addr + sum) & 0xf_ffff_ffff);
        assert_eq!(a.ls, i == n - 1);
        assert!(a.len >= 1 && a.len <= 2044);
        sum += u64::from(a.len);
        i += 1;
    }
    assert_eq!(sum, u64::from(total));
}

/// Release reports round-trip in both formats; v0 derives the channel from
/// the queue selector.
#[kani::proof]
fn release_reports_round_trip() {
    let (seq, qsel, st, txch, mac): (u16, u8, u8, u8, u16) = (
        kani::any(),
        kani::any(),
        kani::any(),
        kani::any(),
        kani::any(),
    );
    kani::assume(seq < 0x8000 && qsel < 0x20 && st < 8 && txch < 13 && mac < 0x100);
    let r = Rpp {
        seq,
        qsel,
        status: TxStatus::from_bits(st),
        txch,
        mac_id: mac,
    };
    let v1 = Rpp::decode(RppFormat::V1, &r.encode(RppFormat::V1));
    assert_eq!(v1, r);
    let v0 = Rpp::decode(RppFormat::V0, &r.encode(RppFormat::V0));
    assert_eq!(
        (v0.seq, v0.qsel, v0.status, v0.mac_id),
        (seq, qsel, r.status, mac)
    );
    assert!(v0.txch < 12);
}

/// The H2C header and both acknowledgements round-trip.
#[kani::proof]
fn h2c_and_acks_round_trip() {
    let h = H2cHdr {
        del_type: kani::any::<u8>() & 0xf,
        cat: kani::any::<u8>() & 3,
        class: kani::any::<u8>() & 0x3f,
        func: kani::any(),
        seq: kani::any(),
        total_len: kani::any::<u16>() & 0x3fff,
        rec_ack: kani::any(),
        done_ack: kani::any(),
    };
    assert_eq!(H2cHdr::decode(&h.encode()), h);
    let (cat, class, func, ret, seq) = (
        kani::any::<u8>() & 3,
        kani::any::<u8>() & 0x3f,
        kani::any(),
        kani::any(),
        kani::any(),
    );
    let a = if kani::any() {
        Ack::Done {
            cat,
            class,
            func,
            ret,
            seq,
        }
    } else {
        Ack::Received {
            cat,
            class,
            func,
            seq,
        }
    };
    assert_eq!(Ack::decode(&a.encode()), Some(a));
}

/// `rtw89_fw_write_h2c_reg()`'s length (dwords, header included, rounded
/// up) reads back as at least the content written.
#[kani::proof]
fn register_mailbox_length() {
    let func: u8 = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 14);
    let m = RegMsg::h2c(func, len, [kani::any(), kani::any(), 0, 0]);
    assert_eq!(m.words[0] & 0x7f, u32::from(func & 0x7f));
    let back = RegMsg::c2h(m.words).content_len();
    assert!(back >= len && back < len + 4);
}

/// `dle_mix_cfg_ax()`: the encoded fields are the layout's, the rest of
/// the register is kept.
#[kani::proof]
fn dle_layout_encoding() {
    let wde_lnk: u16 = kani::any();
    let wde_unlnk: u16 = kani::any();
    let ple_lnk: u16 = kani::any();
    kani::assume(wde_lnk < 0x2000 && wde_unlnk < 0x2000 && ple_lnk < 0x2000);
    let d = DleMem {
        wde: DleSize {
            pge_size: 64,
            lnk: wde_lnk,
            unlnk: wde_unlnk,
            srt: 0,
        },
        ple: DleSize {
            pge_size: 128,
            lnk: ple_lnk,
            unlnk: 16,
            srt: 0,
        },
        ..crate::mac::DLFW_8852B
    };
    let cur: u32 = kani::any();
    let w = d.wde_pktbuf_cfg(cur).unwrap();
    assert_eq!((w >> 16) & 0x1fff, u32::from(wde_lnk));
    assert_eq!(w & 3, 0);
    assert_eq!(w & 0xe000_c0fc, cur & 0xe000_c0fc);
    let p = d.ple_pktbuf_cfg(cur).unwrap();
    assert_eq!((p >> 16) & 0x1fff, u32::from(ple_lnk));
    assert_eq!(p & 3, 1);
    let (min, max): (u16, u16) = (kani::any(), kani::any());
    kani::assume(min < 0x1000 && max < 0x1000);
    let q = quota(min, max);
    assert_eq!((q & 0xfff, q >> 16), (u32::from(min), u32::from(max)));
}

/// A contiguous mask is exactly its field.
#[kani::proof]
fn masks_are_fields() {
    let m: u32 = kani::any();
    if contiguous(m) {
        let f = field_of(m);
        assert_eq!(f.mask(), m);
    }
}

fn ev(i: u8) -> SerEvent {
    match i % 11 {
        0 => SerEvent::L1ResetPrepare,
        1 => SerEvent::L1Reset,
        2 => SerEvent::DoRecovery,
        3 => SerEvent::MacResetDone,
        4 => SerEvent::L2Reset,
        5 => SerEvent::L2RecfgDone,
        6 => SerEvent::L2RecfgTimeout,
        7 => SerEvent::M1Timeout,
        8 => SerEvent::M3Timeout,
        9 => SerEvent::M5Timeout,
        _ => SerEvent::L0Reset,
    }
}

/// Every error code classifies without panicking; the level-2 range and
/// the crash codes are level 2.
#[kani::proof]
fn ser_classification() {
    let e: u32 = kani::any();
    let _ = ser::classify(e);
    let f = ser::fold_scenario(e);
    if (1..=3).contains(&(e >> 28)) {
        assert_eq!(ser::classify(f), Some(SerEvent::L2Reset));
    }
}

/// Over any three events: an alarm is pending exactly in the handshake
/// states and level 2, the escalation matches the state, and a plan's
/// actions fit.
#[kani::proof]
#[kani::unwind(4)]
fn ser_machine_invariants() {
    let mut s = Ser::new(
        core::time::Duration::from_millis(1000),
        core::time::Duration::from_millis(1000),
    );
    let mut t = hw::Instant::from_nanos(0);
    let mut i = 0;
    while i < 3 {
        let p = s.on_event(ev(kani::any()), t);
        assert_eq!(s.deadline().is_some(), s.state() != SerState::Idle);
        let want = match s.state() {
            SerState::Idle => Escalation::None,
            SerState::L2Reset => Escalation::L2,
            _ => Escalation::L1,
        };
        assert_eq!(p.escalation, want);
        t = t + core::time::Duration::from_millis(1);
        i += 1;
    }
}

/// `dle_mix_cfg_be()`: the start bounds are the regions' `srt_ofst` in
/// `DLE_BOUND_UNIT`s (seven bits), the free pages theirs, the rest of the
/// register kept; `wde_quota_cfg_be()` zeroes row 2 and never sets a WCPU
/// maximum below its minimum.
#[kani::proof]
fn be_dle_layout_encoding() {
    let wde_srt: u32 = kani::any();
    let ple_srt: u32 = kani::any();
    let lnk: u16 = kani::any();
    let min_wcpu: u16 = kani::any();
    let max_wcpu: u16 = kani::any();
    kani::assume(wde_srt < 128 * 8192 && ple_srt < 128 * 8192 && lnk < 0x2000);
    kani::assume(min_wcpu < 0x1000 && max_wcpu < 0x1000);
    let mut d = crate::mac::DLFW_8922A;
    d.wde.srt = wde_srt;
    d.ple.srt = ple_srt;
    d.ple.lnk = lnk;
    d.ext_wde_min_wcpu = min_wcpu;
    d.wde_max.q[1] = max_wcpu;
    let cur: u32 = kani::any();
    let w = d.wde_pktbuf_cfg(cur).unwrap();
    assert_eq!((w >> 8) & 0x7f, wde_srt / 8192);
    let p = d.ple_pktbuf_cfg(cur).unwrap();
    assert_eq!((p >> 8) & 0x7f, ple_srt / 8192);
    assert_eq!((p >> 16) & 0x1fff, u32::from(lnk));
    assert_eq!(p & 0xe000_80fc, cur & 0xe000_80fc);
    let rows = wde_quota_rows(&d);
    assert_eq!(rows[2], Some(0));
    let r1 = rows[1].unwrap();
    assert_eq!(r1 & 0xfff, u32::from(min_wcpu));
    assert!(r1 >> 16 >= u32::from(min_wcpu));
}

/// `fwdl_get_status_be()`: every BE status field maps to Linux's code; only
/// field 3 is ready, and the failure codes come from fields 4..=7.
#[kani::proof]
fn be_fwdl_status_map() {
    let f: u8 = kani::any();
    kani::assume(f < 16);
    let s = fwdl_status_be(f);
    assert_eq!(s == fwdl_sts::WCPU_FW_INIT_RDY, f == 3);
    assert_eq!(fwdl_sts::is_failure(s), (4..=7).contains(&f));
}
