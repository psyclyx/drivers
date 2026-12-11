//! Interrupts: cause decoding, `IVAR` placement, `EIMS` bookkeeping and
//! interrupt throttling as pure functions (Linux `igc_main.c`:
//! `igc_intr()`, `igc_intr_msi()`, `igc_msix_other()`, `igc_write_ivar()`,
//! `igc_assign_vector()`, `igc_configure_msix()`, `igc_irq_enable()`,
//! `igc_irq_disable()`, `igc_update_itr()`, `igc_set_itr()`,
//! `igc_update_ring_itr()`, `igc_write_itr()`).
//!
//! The I225 has one vector scheme: igb's 82580+ row-major `IVAR`
//! (`pure_igb::irq::IvarScheme::RowMajor`). The moderation algorithm is
//! igb's, with one difference: igc fixes the rate at 4000/s only at 10 and
//! 100 Mb/s (igb at anything but 1000), so 2.5 Gb/s is moderated
//! dynamically.

use pure_hw::{Mmio, Reg};

use crate::regs::{IVAR_VALID, Icr, ivar, val};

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
pub struct IrqEvents {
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
pub fn decode_icr(icr: Icr) -> IrqEvents {
    IrqEvents {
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

/// `IGC_START_ITR`: ~6000 interrupts/s.
pub const START_ITR: u32 = 648;
/// `IGC_4K_ITR`.
pub const ITR_4K: u32 = 980;
/// `IGC_20K_ITR`.
pub const ITR_20K: u32 = 196;
/// `IGC_70K_ITR`.
pub const ITR_70K: u32 = 56;

/// `enum latency_range`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum LatencyRange {
    /// `lowest_latency`: 70k ints/s.
    #[default]
    Lowest,
    /// `low_latency`: 20k.
    Low,
    /// `bulk_latency`: 4k.
    Bulk,
}

/// igc's "non-gigabit speeds": 10 and 100 Mb/s get a fixed 4000/s (no
/// link, 1000 and 2500 are moderated).
#[inline]
#[must_use]
pub const fn fixed_rate_speed(link_mbps: u32) -> bool {
    matches!(link_mbps, 10 | 100)
}

/// `igc_update_itr()`: the next latency range from one interval's
/// `packets` and `bytes` on a ring container.
#[inline]
#[must_use]
pub const fn update_itr(current: LatencyRange, packets: u32, bytes: u32) -> LatencyRange {
    if packets == 0 {
        return current;
    }
    let per = bytes / packets;
    match current {
        LatencyRange::Lowest => {
            if per > 8000 {
                LatencyRange::Bulk
            } else if packets < 5 && bytes > 512 {
                LatencyRange::Low
            } else {
                current
            }
        }
        LatencyRange::Low => {
            if bytes > 10000 {
                if per > 8000 || packets < 10 || per > 1200 {
                    LatencyRange::Bulk
                } else if packets > 35 {
                    LatencyRange::Lowest
                } else {
                    current
                }
            } else if per > 2000 {
                LatencyRange::Bulk
            } else if packets <= 2 && bytes < 512 {
                LatencyRange::Lowest
            } else {
                current
            }
        }
        LatencyRange::Bulk => {
            if bytes > 25000 {
                if packets > 35 {
                    LatencyRange::Low
                } else {
                    current
                }
            } else if bytes < 1500 {
                LatencyRange::Low
            } else {
                current
            }
        }
    }
}

/// `igc_set_itr()`: the new `itr_val` from the Rx and Tx ranges, biased
/// toward bulk when the rate rises ("adding intermediate steps when
/// interrupt rate is increasing"). `conservative` is `itr_setting == 3`.
#[inline]
#[must_use]
pub const fn set_itr(
    itr_val: u32,
    rx: LatencyRange,
    tx: LatencyRange,
    link_mbps: u32,
    conservative: bool,
) -> u32 {
    let new_itr = if fixed_rate_speed(link_mbps) {
        ITR_4K
    } else {
        let mut current = if (rx as u8) > (tx as u8) { rx } else { tx };
        if matches!(current, LatencyRange::Lowest) && conservative {
            current = LatencyRange::Low;
        }
        match current {
            LatencyRange::Lowest => ITR_70K,
            LatencyRange::Low => ITR_20K,
            LatencyRange::Bulk => ITR_4K,
        }
    };
    if new_itr == itr_val {
        return itr_val;
    }
    if new_itr > itr_val {
        let step = (new_itr * itr_val) / (new_itr + (itr_val >> 2));
        if step > new_itr { step } else { new_itr }
    } else {
        new_itr
    }
}

/// `igc_update_ring_itr()`: the ITR for a queue-pair vector from the
/// average wire size of the interval; `None` means no work was done
/// (keep the value).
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
    if fixed_rate_speed(link_mbps) {
        return Some(ITR_4K);
    }
    let mut avg = match rx_bytes.checked_div(rx_packets) {
        Some(a) => a,
        None => 0,
    };
    if let Some(t) = tx_bytes.checked_div(tx_packets)
        && t > avg
    {
        avg = t;
    }
    if avg == 0 {
        return None;
    }
    // "Add 24 bytes to size to account for CRC, preamble, and gap"
    avg = avg.saturating_add(24);
    // "Don't starve jumbo frames"
    if avg > 3000 {
        avg = 3000;
    }
    // "Give a little boost to mid-size frames"
    let mut new_val = if avg > 300 && avg < 1200 {
        avg / 3
    } else {
        avg / 2
    };
    if new_val < ITR_20K && conservative {
        new_val = ITR_20K;
    }
    Some(new_val)
}

/// `igc_write_itr()`: `itr_val & IGC_QVECTOR_MASK`, zero becomes
/// `IGC_ITR_VAL_MASK`, with `CNT_IGNR`.
#[inline]
#[must_use]
pub const fn eitr_value(itr_val: u32) -> u32 {
    let mut v = itr_val & val::QVECTOR_MASK;
    if v == 0 {
        v = val::ITR_VAL_MASK;
    }
    v | val::EITR_CNT_IGNR
}

/// The initial `itr_val` for an ITR setting: 1 and 3 are dynamic and
/// start at `IGC_START_ITR`; 0 is "no moderation"; anything else is a
/// fixed interval.
#[inline]
#[must_use]
pub const fn initial_itr(itr_setting: u32) -> u32 {
    match itr_setting {
        1 | 3 => START_ITR,
        0 => 0,
        n => n & val::QVECTOR_MASK,
    }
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
        let m = pure_hw::ArrayMmio::<0x800>::new();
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
