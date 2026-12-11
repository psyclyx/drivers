//! Interrupts: cause decoding, the three MSI-X vector-allocation schemes,
//! `EIMS`/`EIAC`/`EIAM` bookkeeping and interrupt throttling as pure
//! functions (Linux `igb_main.c`: `igb_intr()`, `igb_intr_msi()`,
//! `igb_msix_other()`, `igb_assign_vector()`, `igb_write_ivar()`,
//! `igb_configure_msix()`, `igb_irq_enable()`, `igb_irq_disable()`,
//! `igb_update_itr()`, `igb_set_itr()`, `igb_update_ring_itr()`,
//! `igb_write_itr()`).
//!
//! The data path never waits, so everything here is synchronous.

use pure_hw::{Mmio, Reg};

use crate::quirks::{IvarScheme, MacType};
use crate::regs::{IVAR_VALID, Icr, eicr, ivar, msixbm};

/// How the caller wired interrupts (`adapter->flags & IGB_FLAG_HAS_MSIX`,
/// `IGB_FLAG_HAS_MSI`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntMode {
    /// INTx, shared; `ICR.INT_ASSERTED` tells us if it was ours.
    Legacy,
    /// MSI.
    Msi,
    /// MSI-X: one vector for other causes, one per queue vector.
    MsiX,
}

/// What an `ICR` read means to the driver (the branches of `igb_intr()`
/// and `igb_msix_other()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IrqEvents {
    /// The device asserted the interrupt (`INT_ASSERTED`); clear on a
    /// shared legacy line means "not ours".
    pub asserted: bool,
    /// Link status change or Rx sequence error: run the watchdog
    /// (`mac.get_link_status = 1`).
    pub link_change: bool,
    /// Receive work (`RXT0`, `RXDMT0`, `RXO`).
    pub rx: bool,
    /// Transmit work (`TXDW`, `TXQE`).
    pub tx: bool,
    /// Device reset asserted (`DRSTA`): schedule `igb_reset_task`.
    pub reset_required: bool,
    /// DMA out of sync (`DOUTSYNC`): count `doosync`, check `WVBR` with VFs.
    pub doutsync: bool,
    /// VM mailbox event (`VMMB`): run `igb_msg_task`.
    pub mailbox: bool,
    /// Time sync (`TS`).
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
        mailbox: icr.is_set(Icr::VMMB),
        timesync: icr.is_set(Icr::TS),
        raw: icr,
    }
}

/// Where a queue's vector byte lives in the `IVAR` array
/// (`igb_write_ivar()`'s `index` and `offset`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IvarEntry {
    /// `IVAR0 + 4 * index`.
    pub reg: Reg<u32>,
    /// Bit offset of the byte (0, 8, 16 or 24).
    pub shift: u8,
}

/// `igb_assign_vector()`'s IVAR placement for `queue` (`rx_queue` or
/// `tx_queue`, the register index) on the 82576 and 82580+ schemes.
/// `None` on the 82575 ([`msixbm_value`] instead).
#[inline]
#[must_use]
pub const fn ivar_entry(scheme: IvarScheme, queue: u8, tx: bool) -> Option<IvarEntry> {
    let q = queue as usize;
    let (index, offset) = match scheme {
        IvarScheme::Msixbm => return None,
        // "82576 uses a table that essentially consists of 2 columns with 8
        // rows. The ordering is column-major so we use the lower 3 bits as
        // the row index, and the 4th bit as the column offset."
        IvarScheme::ColumnMajor => (q & 0x7, (q & 0x8) << 1),
        // "On 82580 and newer ... ordered row-major. So we traverse the
        // table by using bit 0 as the column offset, and the remaining bits
        // as the row index."
        IvarScheme::RowMajor => (q >> 1, (q & 0x1) << 4),
    };
    Some(IvarEntry {
        reg: ivar(index),
        shift: (offset + if tx { 8 } else { 0 }) as u8,
    })
}

/// `igb_write_ivar()`: replace the byte at `entry` with `vector | VALID`.
#[inline]
pub fn write_ivar<M: Mmio>(mmio: &M, entry: IvarEntry, vector: u8) {
    mmio.modify(entry.reg, |v: u32| {
        (v & !(0xFF << entry.shift)) | (u32::from(vector | IVAR_VALID) << entry.shift)
    });
}

/// The vector an `IVAR` word holds at `shift`, if valid (for models and
/// tests).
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

/// `igb_assign_vector()` on the 82575: the `EICR` bitmask written to
/// `MSIXBM(vector)` for a vector serving `rx` and/or `tx` queue (and
/// `OTHER` when the single legacy/MSI vector 0 also takes the other causes).
#[inline]
#[must_use]
pub const fn msixbm_value(rx: Option<u8>, tx: Option<u8>, other: bool) -> u32 {
    let mut m = 0;
    if let Some(r) = rx {
        m |= eicr::RX_QUEUE0 << (r & 0x7);
    }
    if let Some(t) = tx {
        m |= eicr::TX_QUEUE0 << (t & 0x7);
    }
    if other {
        m |= eicr::OTHER;
    }
    m
}

/// `q_vector->eims_value`: the `EICR`/`EIMS` bit(s) of `vector` under
/// `scheme` (`BIT(vector)`, or the 82575 bitmask).
#[inline]
#[must_use]
pub const fn eims_value(scheme: IvarScheme, vector: u8, rx: Option<u8>, tx: Option<u8>) -> u32 {
    match scheme {
        IvarScheme::Msixbm => msixbm_value(rx, tx, false),
        _ => 1u32 << (vector & 31),
    }
}

/// `igb_configure_msix()`'s vector for other causes: 0.
pub const OTHER_VECTOR: u8 = 0;

/// `adapter->eims_other` for the other-causes vector under `scheme`.
#[inline]
#[must_use]
pub const fn eims_other(scheme: IvarScheme) -> u32 {
    match scheme {
        IvarScheme::Msixbm => eicr::OTHER,
        _ => 1 << OTHER_VECTOR,
    }
}

/// The MSIXBM register for `vector` (82575).
#[inline]
#[must_use]
pub const fn msixbm_reg(vector: u8) -> Reg<u32> {
    msixbm(vector as usize)
}

// ---------------------------------------------------------------------------
// Interrupt throttling
// ---------------------------------------------------------------------------

/// `IGB_START_ITR`: ~6000 interrupts/s.
pub const START_ITR: u32 = 648;
/// `IGB_4K_ITR`.
pub const ITR_4K: u32 = 980;
/// `IGB_20K_ITR`.
pub const ITR_20K: u32 = 196;
/// `IGB_70K_ITR`.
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

/// `igb_update_itr()`: the next latency range from one interval's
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

/// `igb_set_itr()`: the new `itr_val` for a vector from its Rx and Tx
/// ranges, biased toward bulk when the rate rises. `conservative` is
/// `*_itr_setting == 3` for the container that decides (Rx if the vector
/// has an Rx ring). Below gigabit the rate is fixed at 4000/s.
#[inline]
#[must_use]
pub const fn set_itr(
    itr_val: u32,
    rx: LatencyRange,
    tx: LatencyRange,
    link_1000: bool,
    conservative: bool,
) -> u32 {
    let new_itr = if link_1000 {
        let mut current = if (rx as u8) > (tx as u8) { rx } else { tx };
        if matches!(current, LatencyRange::Lowest) && conservative {
            current = LatencyRange::Low;
        }
        match current {
            LatencyRange::Lowest => ITR_70K,
            LatencyRange::Low => ITR_20K,
            LatencyRange::Bulk => ITR_4K,
        }
    } else {
        ITR_4K
    };
    if new_itr == itr_val {
        return itr_val;
    }
    // "this attempts to bias the interrupt rate towards Bulk by adding
    // intermediate steps when interrupt rate is increasing"
    if new_itr > itr_val {
        let step = (new_itr * itr_val) / (new_itr + (itr_val >> 2));
        if step > new_itr { step } else { new_itr }
    } else {
        new_itr
    }
}

/// `igb_update_ring_itr()`: the dynamic ITR for a vector in queue-pair
/// mode from the average wire size over the interval. `None` means no
/// work was done (keep the value).
#[inline]
#[must_use]
pub const fn update_ring_itr(
    link_1000: bool,
    rx_packets: u32,
    rx_bytes: u32,
    tx_packets: u32,
    tx_bytes: u32,
    conservative: bool,
) -> Option<u32> {
    if !link_1000 {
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

/// `igb_write_itr()`: the `EITR` register value for `itr_val` (bits 2..15
/// in 4 µs units on 82576+; the 82575 duplicates it in the high half,
/// the rest set `CNT_IGNR`). Zero becomes 4.
#[inline]
#[must_use]
pub const fn eitr_value(mac: MacType, itr_val: u32) -> u32 {
    let mut v = itr_val & 0x7FFC;
    if v == 0 {
        v = 0x4;
    }
    match mac {
        MacType::I82575 => v | (v << 16),
        _ => v | crate::regs::val::EITR_CNT_IGNR,
    }
}

/// `igb_sw_init()`'s ITR setting to the initial `itr_val`: 1 and 3 are
/// dynamic (start at `IGB_START_ITR`); other values are a fixed interval
/// in 4 µs units (`itr_setting <<= 2`, `igb_set_ringparam` semantics).
#[inline]
#[must_use]
pub const fn initial_itr(itr_setting: u32) -> u32 {
    match itr_setting {
        1 | 3 => START_ITR,
        0 => 0,
        n => n & 0x7FFC,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ivar_layouts_follow_igb_assign_vector() {
        // 82576: rx queue 9 -> index 1, offset 16; tx queue 9 -> index 1, offset 24.
        let e = ivar_entry(IvarScheme::ColumnMajor, 9, false).unwrap();
        assert_eq!((e.reg.offset, e.shift), (ivar(1).offset, 16));
        let e = ivar_entry(IvarScheme::ColumnMajor, 9, true).unwrap();
        assert_eq!((e.reg.offset, e.shift), (ivar(1).offset, 24));
        let e = ivar_entry(IvarScheme::ColumnMajor, 0, true).unwrap();
        assert_eq!((e.reg.offset, e.shift), (ivar(0).offset, 8));
        // 82580: rx queue 3 -> index 1, offset 16; tx queue 2 -> index 1, offset 8.
        let e = ivar_entry(IvarScheme::RowMajor, 3, false).unwrap();
        assert_eq!((e.reg.offset, e.shift), (ivar(1).offset, 16));
        let e = ivar_entry(IvarScheme::RowMajor, 2, true).unwrap();
        assert_eq!((e.reg.offset, e.shift), (ivar(1).offset, 8));
        assert!(ivar_entry(IvarScheme::Msixbm, 0, false).is_none());
        assert_eq!(msixbm_value(Some(1), Some(1), false), 0x0202);
        assert_eq!(msixbm_value(None, None, true), 0x8000_0000);
        assert_eq!(eims_value(IvarScheme::ColumnMajor, 3, None, None), 8);
        assert_eq!(eims_other(IvarScheme::Msixbm), eicr::OTHER);
        assert_eq!(eims_other(IvarScheme::RowMajor), 1);
        assert_eq!(ivar_vector(0x0081_0000, 16), Some(1));
        assert_eq!(ivar_vector(0x0001_0000, 16), None);
        let m = pure_hw::ArrayMmio::<0x800>::new();
        write_ivar(&m, e, 2);
        assert_eq!(m.word(ivar(1).offset), 0x0000_8200);
        write_ivar(&m, ivar_entry(IvarScheme::RowMajor, 3, false).unwrap(), 3);
        assert_eq!(m.word(ivar(1).offset), 0x0083_8200);
    }

    #[test]
    fn icr_decode_and_itr() {
        let ev = decode_icr(Icr(0x8000_0084));
        assert!(ev.asserted && ev.link_change && ev.rx && !ev.tx);
        let ev = decode_icr(Icr(0x4000_0101));
        assert!(ev.reset_required && ev.mailbox && ev.tx && !ev.asserted);
        assert_eq!(
            update_itr(LatencyRange::Lowest, 1, 9000),
            LatencyRange::Bulk
        );
        assert_eq!(update_itr(LatencyRange::Lowest, 3, 600), LatencyRange::Low);
        assert_eq!(
            update_itr(LatencyRange::Low, 40, 20000),
            LatencyRange::Lowest
        );
        assert_eq!(update_itr(LatencyRange::Low, 5, 20000), LatencyRange::Bulk);
        assert_eq!(update_itr(LatencyRange::Low, 2, 100), LatencyRange::Lowest);
        assert_eq!(update_itr(LatencyRange::Bulk, 40, 30000), LatencyRange::Low);
        assert_eq!(update_itr(LatencyRange::Bulk, 1, 100), LatencyRange::Low);
        assert_eq!(update_itr(LatencyRange::Bulk, 0, 0), LatencyRange::Bulk);
        assert_eq!(
            set_itr(
                START_ITR,
                LatencyRange::Bulk,
                LatencyRange::Low,
                false,
                true
            ),
            ITR_4K
        );
        assert_eq!(
            set_itr(
                START_ITR,
                LatencyRange::Lowest,
                LatencyRange::Lowest,
                true,
                true
            ),
            ITR_20K
        );
        // a falling interval (rising rate) is taken at once; the bias only
        // applies to a rising interval, where max() always picks the target.
        assert_eq!(
            set_itr(
                ITR_4K,
                LatencyRange::Lowest,
                LatencyRange::Lowest,
                true,
                false
            ),
            ITR_70K
        );
        assert_eq!(
            set_itr(ITR_20K, LatencyRange::Bulk, LatencyRange::Bulk, true, false),
            ITR_4K
        );
        assert_eq!(update_ring_itr(true, 0, 0, 0, 0, false), None);
        assert_eq!(update_ring_itr(false, 0, 0, 0, 0, false), Some(ITR_4K));
        assert_eq!(
            update_ring_itr(true, 10, 1500 * 10, 0, 0, false),
            Some(1524 / 2)
        );
        assert_eq!(
            update_ring_itr(true, 10, 600 * 10, 0, 0, false),
            Some(624 / 3)
        );
        assert_eq!(update_ring_itr(true, 10, 640, 0, 0, true), Some(ITR_20K));
        assert_eq!(update_ring_itr(true, 1, 9000, 0, 0, false), Some(1500));
        assert_eq!(eitr_value(MacType::I82576, 0x288), 0x288 | 0x8000_0000);
        assert_eq!(eitr_value(MacType::I82575, 0x288), 0x288 | (0x288 << 16));
        assert_eq!(eitr_value(MacType::I210, 0), 4 | 0x8000_0000);
        assert_eq!(initial_itr(3), START_ITR);
        assert_eq!(initial_itr(100), 100);
        assert_eq!(initial_itr(0), 0);
    }
}
