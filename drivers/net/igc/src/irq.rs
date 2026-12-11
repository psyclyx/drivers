//! Interrupts: cause decoding, `IVAR` placement, `EIMS` bookkeeping and
//! interrupt throttling as pure functions (Linux `igc_main.c`:
//! `igc_intr()`, `igc_intr_msi()`, `igc_msix_other()`, `igc_write_ivar()`,
//! `igc_assign_vector()`, `igc_configure_msix()`, `igc_irq_enable()`,
//! `igc_irq_disable()`, `igc_update_itr()`, `igc_set_itr()`,
//! `igc_update_ring_itr()`, `igc_write_itr()`).
//!
//! The I225 has one vector scheme: igb's 82580+ row-major `IVAR`
//! (`igb::irq::IvarScheme::RowMajor`). The moderation algorithm is
//! igb's, with one difference: igc fixes the rate at 4000/s only at 10 and
//! 100 Mb/s (igb at anything but 1000), so 2.5 Gb/s is moderated
//! dynamically.

use hw::{Mmio, Reg};

use crate::regs::{IVAR_VALID, Icr, ivar};

/// How the caller wired interrupts (`adapter->msix_entries`,
/// `IGC_FLAG_HAS_MSI`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntMode {
    /// INTx, shared; `ICR.INT_ASSERTED` tells us if it was ours.
    Legacy,
    /// MSI.
    Msi,
    /// MSI-X: vector 0 for other causes, then one per queue vector.
    MsiX,
}

/// What an `ICR` read means (the branches of `igc_intr()`,
/// `igc_intr_msi()` and `igc_msix_other()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// `INT_ASSERTED`; clear on a shared legacy line means "not ours".
    pub asserted: bool,
    /// `LSC` or `RXSEQ`: set `get_link_status` and run the watchdog.
    pub link_change: bool,
    /// Receive work (`RXT0`, `RXDMT0`, `RXO`).
    pub rx: bool,
    /// Transmit work (`TXDW`, `TXQE`).
    pub tx: bool,
    /// `DRSTA`: schedule `igc_reset_task`.
    pub reset_required: bool,
    /// `DOUTSYNC`: count `doosync`.
    pub doutsync: bool,
    /// `TS`: time sync (`igc_tsync_interrupt()`; PTP is a gap).
    pub timesync: bool,
    /// The raw register value.
    pub raw: Icr,
}

/// Decode an `ICR` value.
#[inline]
#[must_use]
pub fn decode_icr(icr: Icr) -> Irq {
    Irq {
        asserted: icr.is_set(Icr::INT_ASSERTED),
        link_change: icr.is_set(Icr::LSC) || icr.is_set(Icr::RXSEQ),
        rx: icr.is_set(Icr::RXT0) || icr.is_set(Icr::RXDMT0) || icr.is_set(Icr::RXO),
        tx: icr.is_set(Icr::TXDW) || icr.is_set(Icr::TXQE),
        reset_required: icr.is_set(Icr::DRSTA),
        doutsync: icr.is_set(Icr::DOUTSYNC),
        timesync: icr.is_set(Icr::TS),
        raw: icr,
    }
}

/// Where a queue's vector byte lives in the `IVAR` array.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IvarEntry {
    /// `IVAR0 + 4 * index`.
    pub reg: Reg<u32>,
    /// Bit offset of the byte (0, 8, 16 or 24).
    pub shift: u8,
}

/// `igc_assign_vector()`: row `queue >> 1`, column `(queue & 1) << 4`,
/// plus 8 for Tx.
#[inline]
#[must_use]
pub const fn ivar_entry(queue: u8, tx: bool) -> IvarEntry {
    let q = queue as usize;
    IvarEntry {
        reg: ivar(q >> 1),
        shift: (((q & 1) << 4) + if tx { 8 } else { 0 }) as u8,
    }
}

/// `igc_write_ivar()`: replace the byte at `entry` with `vector | VALID`.
#[inline]
pub fn write_ivar<M: Mmio>(mmio: &M, entry: IvarEntry, vector: u8) {
    mmio.modify(entry.reg, |v: u32| {
        (v & !(0xFF << entry.shift)) | (u32::from(vector | IVAR_VALID) << entry.shift)
    });
}

/// The vector an `IVAR` word holds at `shift`, if valid (models, tests).
#[inline]
#[must_use]
pub const fn ivar_vector(word: u32, shift: u8) -> Option<u8> {
    let b = (word >> shift) as u8;
    if b & IVAR_VALID != 0 {
        Some(b & 0x1F)
    } else {
        None
    }
}

/// `igc_configure_msix()`'s vector for other causes.
pub const OTHER_VECTOR: u8 = 0;
/// `MAX_MSIX_ENTRIES`: the other vector plus up to nine queue vectors.
pub const MAX_VECTORS: u8 = 10;

/// `IVAR_MISC` pointing the other causes at `vector` (`(vector | VALID) << 8`).
#[inline]
#[must_use]
pub const fn ivar_misc(vector: u8) -> u32 {
    ((vector | IVAR_VALID) as u32) << 8
}

/// `q_vector->eims_value` / `adapter->eims_other`: `BIT(vector)`.
#[inline]
#[must_use]
pub const fn eims_value(vector: u8) -> u32 {
    1u32 << (vector & 31)
}

// ---------------------------------------------------------------------------
// Interrupt throttling
// ---------------------------------------------------------------------------

pub use intel_eth::itr::{
    ITR_4K, ITR_20K, ITR_70K, LatencyRange, START_ITR, initial_itr, update_itr,
};

/// igc's "non-gigabit speeds": 10 and 100 Mb/s get a fixed 4000/s (no
/// link, 1000 and 2500 are moderated; igb fixes everything but 1000).
#[inline]
#[must_use]
pub const fn fixed_rate_speed(link_mbps: u32) -> bool {
    matches!(link_mbps, 10 | 100)
}

/// `igc_set_itr()` (`intel-eth`'s, with igc's fixed-rate speeds): the new
/// `itr_val` from the Rx and Tx ranges. `conservative` is
/// `itr_setting == 3`.
#[inline]
#[must_use]
pub const fn set_itr(
    itr_val: u32,
    rx: LatencyRange,
    tx: LatencyRange,
    link_mbps: u32,
    conservative: bool,
) -> u32 {
    intel_eth::itr::set_itr(itr_val, rx, tx, !fixed_rate_speed(link_mbps), conservative)
}

/// `igc_update_ring_itr()` (`intel-eth`'s, with igc's fixed-rate speeds):
/// `None` means no work was done (keep the value).
#[inline]
#[must_use]
pub const fn update_ring_itr(
    link_mbps: u32,
    rx_packets: u32,
    rx_bytes: u32,
    tx_packets: u32,
    tx_bytes: u32,
    conservative: bool,
) -> Option<u32> {
    intel_eth::itr::update_ring_itr(
        !fixed_rate_speed(link_mbps),
        rx_packets,
        rx_bytes,
        tx_packets,
        tx_bytes,
        conservative,
    )
}

/// `igc_write_itr()`: the interval bits, zero becoming `IGC_ITR_VAL_MASK`,
/// with `CNT_IGNR`.
#[inline]
#[must_use]
pub const fn eitr_value(itr_val: u32) -> u32 {
    intel_eth::itr::eitr_interval(itr_val) | intel_eth::itr::EITR_CNT_IGNR
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ivar_layout_follows_igc_assign_vector() {
        let e = ivar_entry(3, false);
        assert_eq!((e.reg.offset, e.shift), (ivar(1).offset, 16));
        let e = ivar_entry(2, true);
        assert_eq!((e.reg.offset, e.shift), (ivar(1).offset, 8));
        let e = ivar_entry(0, true);
        assert_eq!((e.reg.offset, e.shift), (ivar(0).offset, 8));
        assert_eq!(ivar_misc(0), 0x8000);
        assert_eq!(eims_value(3), 8);
        let m = hw::ArrayMmio::<0x800>::new();
        write_ivar(&m, ivar_entry(2, true), 2);
        write_ivar(&m, ivar_entry(3, false), 3);
        assert_eq!(m.word(ivar(1).offset), 0x0083_8200);
        assert_eq!(ivar_vector(0x0083_8200, 16), Some(3));
        assert_eq!(ivar_vector(0x0003_8200, 16), None);
    }

    #[test]
    fn icr_decode_and_itr() {
        let ev = decode_icr(Icr(0x8000_0084));
        assert!(ev.asserted && ev.link_change && ev.rx && !ev.tx);
        let ev = decode_icr(Icr(0x5008_0001));
        assert!(ev.reset_required && ev.doutsync && ev.timesync && ev.tx && !ev.asserted);
        assert_eq!(
            update_itr(LatencyRange::Lowest, 1, 9000),
            LatencyRange::Bulk
        );
        assert_eq!(
            update_itr(LatencyRange::Low, 40, 20000),
            LatencyRange::Lowest
        );
        assert_eq!(update_itr(LatencyRange::Bulk, 0, 0), LatencyRange::Bulk);
        assert_eq!(
            set_itr(START_ITR, LatencyRange::Bulk, LatencyRange::Low, 100, true),
            ITR_4K
        );
        assert_eq!(
            set_itr(
                START_ITR,
                LatencyRange::Lowest,
                LatencyRange::Lowest,
                2500,
                true
            ),
            ITR_20K
        );
        assert_eq!(
            set_itr(
                ITR_4K,
                LatencyRange::Lowest,
                LatencyRange::Lowest,
                2500,
                false
            ),
            ITR_70K
        );
        assert_eq!(update_ring_itr(2500, 0, 0, 0, 0, false), None);
        assert_eq!(update_ring_itr(10, 0, 0, 0, 0, false), Some(ITR_4K));
        assert_eq!(
            update_ring_itr(0, 10, 15000, 0, 0, false),
            Some(1524 / 2),
            "no link is dynamic in igc"
        );
        assert_eq!(update_ring_itr(2500, 10, 6000, 0, 0, false), Some(624 / 3));
        assert_eq!(update_ring_itr(1000, 10, 640, 0, 0, true), Some(ITR_20K));
        assert_eq!(eitr_value(0x288), 0x8000_0288);
        assert_eq!(eitr_value(0), 0x8000_0004);
        assert_eq!(initial_itr(3), START_ITR);
        assert_eq!(initial_itr(100), 100);
    }
}
