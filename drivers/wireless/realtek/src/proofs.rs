//! Kani bounded proofs for the ring index arithmetic: TX and RX (both
//! `eq_is_full` conventions), each against rtw88's and rtw89's literal
//! Linux expressions, and the index register fields.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p realtek`. Symbolic lengths are bounded with
//! `kani::assume` before they index anything.

#![allow(dead_code)]

use crate::ring::{BdIndex, avail_desc, distance, hw_idx};

/// Rings up to this many descriptors are explored exhaustively; the
/// arithmetic does not depend on the length beyond `len < 2^12`.
const LEN_MAX: u16 = 64;

fn any_ring() -> BdIndex {
    let (len, wp, rp): (u16, u16, u16) = (kani::any(), kani::any(), kani::any());
    kani::assume((2..=LEN_MAX).contains(&len) && wp < len && rp < len);
    BdIndex::restore(len, wp, rp).unwrap()
}

/// rtw88's `avail_desc()` is the room check, always leaves one descriptor
/// empty, and `tx_advance` takes exactly what it allows.
#[kani::proof]
fn tx_avail_is_rtw88s_and_holds_one_back() {
    let mut r = any_ring();
    let avail = r.tx_avail();
    let (len, wp, rp) = (u32::from(r.len()), u32::from(r.wp()), u32::from(r.rp()));
    let linux = if rp > wp {
        rp - wp - 1
    } else {
        len - wp + rp - 1
    };
    assert!(u32::from(avail) == linux);
    assert!(avail + r.tx_in_flight() == r.len() - 1);
    let n: u16 = kani::any();
    let before = r;
    let ok = r.tx_advance(n);
    assert!(ok == (n <= avail));
    if ok {
        assert!(r.wp() == ((u32::from(before.wp()) + u32::from(n)) % len) as u16);
        assert!(r.tx_avail() == avail - n);
    } else {
        assert!(r == before);
    }
}

/// `rtw89_pci_get_avail_txbd_num()` is the room check, always leaves one
/// descriptor empty, and `tx_advance` takes exactly what it allows.
#[kani::proof]
fn tx_avail_is_rtw89s_and_advance() {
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

/// `rtw_pci_tx_isr()`'s count for every register value whose device index
/// the host published, and refusal of every other.
#[kani::proof]
fn tx_recalc_counts_like_rtw88() {
    let mut r = any_ring();
    let reg: u32 = kani::any();
    let cur = hw_idx(reg);
    let before = r;
    match r.tx_recalc(reg) {
        Some(cnt) => {
            let (len, rp, c) = (before.len(), before.rp(), cur);
            let linux = if c >= rp { c - rp } else { len - (rp - c) };
            assert!(cnt == linux);
            assert!(cnt <= before.tx_in_flight());
            assert!(r.rp() == cur && r.wp() == before.wp());
        }
        None => {
            assert!(
                cur >= before.len()
                    || distance(before.len(), before.rp(), cur) > before.tx_in_flight()
            );
            assert!(r == before);
        }
    }
}

/// `rtw89_pci_dma_recalc(tx = true)`: the count is Linux's, never more than
/// was published, and a device index outside the ring (or beyond the
/// host's) changes nothing, whatever the host field holds.
#[kani::proof]
fn tx_recalc_is_rtw89s_and_bounded() {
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

/// `rtw_pci_get_hw_rx_ring_nr()` and the host's catch-up in
/// `rtw_pci_rx_napi()`: for every register value, the count names the
/// device's index as a slot, and after consuming it the host index is the
/// device's; an index outside the ring is refused and changes nothing.
#[kani::proof]
fn rx_recalc_then_advance_meets_the_device() {
    let mut r = any_ring();
    let eq: bool = kani::any();
    let reg: u32 = kani::any();
    let cur = hw_idx(reg);
    let before = r;
    match r.rx_recalc(reg, eq) {
        Some(n) => {
            assert!(n < r.len());
            assert!(r.rx_slot(n, eq) == cur);
            assert!(r.rp() == cur);
            r.rx_advance(n);
            assert!(r.rx_next(eq) == cur);
        }
        None => {
            assert!(cur >= r.len());
            assert!(r == before);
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

/// After a reset, an RX ring's first buffer is slot 0 under either
/// convention, and a TX ring is empty.
#[kani::proof]
fn rx_reset_starts_at_slot_zero() {
    let mut r = any_ring();
    let eq: bool = kani::any();
    r.reset_rx(eq);
    assert_eq!(r.rx_next(eq), 0);
    assert_eq!(r.rp(), 0);
    r.reset();
    assert_eq!(r.tx_in_flight(), 0);
}

/// `avail_desc()` never exceeds the ring.
#[kani::proof]
fn avail_desc_is_bounded() {
    let (len, wp, rp): (u16, u16, u16) = (kani::any(), kani::any(), kani::any());
    kani::assume(len >= 2 && len <= 0xfff && wp < len && rp < len);
    assert!(avail_desc(wp, rp, len) < len);
}

/// The index register fields.
#[kani::proof]
fn index_fields() {
    let reg: u32 = kani::any();
    assert!(hw_idx(reg) < 0x1000);
    assert_eq!(hw_idx(reg), ((reg >> 16) & 0xfff) as u16);
    assert_eq!(u32::from(crate::ring::host_idx(reg)), reg & 0xfff);
}
