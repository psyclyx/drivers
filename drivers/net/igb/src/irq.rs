//! Interrupts: cause decoding, the three MSI-X vector-allocation schemes,
//! `EIMS`/`EIAC`/`EIAM` bookkeeping and interrupt throttling as pure
//! functions (Linux `igb_main.c`: `igb_intr()`, `igb_intr_msi()`,
//! `igb_msix_other()`, `igb_assign_vector()`, `igb_write_ivar()`,
//! `igb_configure_msix()`, `igb_irq_enable()`, `igb_irq_disable()`,
//! `igb_update_itr()`, `igb_set_itr()`, `igb_update_ring_itr()`,
//! `igb_write_itr()`).
//!
//! The data path never waits, so everything here is synchronous.

use hw::{Mmio, Reg};

use crate::quirks::{IvarScheme, MacType};
use crate::regs::{EIMS, IAM, ICR, IMS, IVAR_VALID, Icr, eicr, ivar, msixbm};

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

/// The interrupt context's view of the device: BAR0 and the masks fixed
/// at attach. `take_irq` reads and acknowledges the cause register and
/// returns plain data; it takes no `hal`, so it cannot wait, log or
/// format, and it holds none of the controller's state, so an interrupt
/// can be taken while a control operation (a watchdog, a reset) holds
/// the [`Controller`](crate::ctrl::Controller). The owner of the
/// controller applies the result with
/// [`Controller::on_irq`](crate::ctrl::Controller::on_irq).
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    mode: IntMode,
    eims_other: u32,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle over `regs` for interrupts wired as `mode`, with the
    /// MAC's "other causes" `EIMS` bit.
    pub const fn new(regs: M, mode: IntMode, eims_other: u32) -> Self {
        Self {
            regs,
            mode,
            eims_other,
        }
    }

    /// Read `ICR` (which clears it and, with `IAM`, masks the causes):
    /// the top of `igb_intr()` / `igb_intr_msi()` / `igb_msix_other()`.
    /// On a shared legacy line a cause without `INT_ASSERTED` is "not
    /// ours" and comes back empty.
    #[inline]
    pub fn take_irq(&self) -> IrqEvents {
        let ev = decode_icr(self.regs.read(ICR));
        if self.mode == IntMode::Legacy && !ev.asserted {
            return IrqEvents::default();
        }
        ev
    }

    /// Re-arm the "other" vector after `take_irq` in MSI-X mode
    /// (`igb_msix_other()`: `wr32(E1000_EIMS, adapter->eims_other)`).
    #[inline]
    pub fn rearm_other(&self) {
        self.regs.write(EIMS, self.eims_other);
    }

    /// Re-arm a queue vector after its poll (`igb_ring_irq_enable()`):
    /// `EIMS = eims_value` with MSI-X; the legacy/MSI causes otherwise
    /// (`igb_irq_enable()`'s `IMS`/`IAM`).
    #[inline]
    pub fn rearm_queue(&self, eims_value: u32) {
        if self.mode == IntMode::MsiX {
            self.regs.write(EIMS, eims_value);
        } else {
            let v = Icr(Icr::ENABLE_MASK.0).with(Icr::DRSTA, 1);
            self.regs.write(IMS, v);
            self.regs.write(IAM, v);
        }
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
// Interrupt throttling: the algorithm is `intel_eth::itr`
// ---------------------------------------------------------------------------

pub use intel_eth::itr::{
    ITR_4K, ITR_20K, ITR_70K, LatencyRange, START_ITR, initial_itr, set_itr, update_itr,
    update_ring_itr,
};

/// `igb_write_itr()`: the `EITR` register value for `itr_val` (bits 2..15
/// in 4 µs units on 82576+; the 82575 duplicates it in the high half,
/// the rest set `CNT_IGNR`). Zero becomes 4.
#[inline]
#[must_use]
pub const fn eitr_value(mac: MacType, itr_val: u32) -> u32 {
    let v = intel_eth::itr::eitr_interval(itr_val);
    match mac {
        MacType::I82575 => v | (v << 16),
        _ => v | crate::regs::val::EITR_CNT_IGNR,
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
        let m = hw::ArrayMmio::<0x800>::new();
        write_ivar(&m, e, 2);
        assert_eq!(m.word(ivar(1).offset), 0x0000_8200);
        write_ivar(&m, ivar_entry(IvarScheme::RowMajor, 3, false).unwrap(), 3);
        assert_eq!(m.word(ivar(1).offset), 0x0083_8200);
    }

    #[test]
    fn icr_decode_and_eitr() {
        let ev = decode_icr(Icr(0x8000_0084));
        assert!(ev.asserted && ev.link_change && ev.rx && !ev.tx);
        let ev = decode_icr(Icr(0x4000_0101));
        assert!(ev.reset_required && ev.mailbox && ev.tx && !ev.asserted);
        assert_eq!(eitr_value(MacType::I82576, 0x288), 0x288 | 0x8000_0000);
        assert_eq!(eitr_value(MacType::I82575, 0x288), 0x288 | (0x288 << 16));
        assert_eq!(eitr_value(MacType::I210, 0), 4 | 0x8000_0000);
    }
}
