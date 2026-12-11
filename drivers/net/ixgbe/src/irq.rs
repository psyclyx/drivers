//! Interrupts: cause decoding, `IVAR` placement, the `EIMS` masks and the
//! interrupt context's handle (Linux `ixgbe_main.c` `ixgbe_set_ivar()`,
//! `ixgbe_configure_msix()`, `ixgbe_configure_msi_and_legacy()`,
//! `ixgbe_write_eitr()`, `ixgbe_irq_enable()`, `ixgbe_irq_enable_queues()`,
//! `ixgbe_irq_disable()`, `ixgbe_intr()`, `ixgbe_msix_other()`,
//! `ixgbe_check_lsc()`).
//!
//! Every queue cause has a byte in the `IVAR` array (row `queue >> 1`,
//! byte `16 (queue & 1) + 8 direction`), naming the MSI-X vector and
//! carrying `IXGBE_IVAR_ALLOC_VAL`; the "other" causes have a byte in
//! `IVAR_MISC`. The data path never waits, so everything here is sync.

use hw::{Mmio, Reg};

use crate::quirks::MacType;
use crate::regs::{
    EICR, EICS, EIMC, EIMS, EITR_CNT_WDIS, IVAR_ALLOC_VAL, IVAR_MISC, MAX_EITR, eicr, eims_ex, ivar,
};

/// How the caller wired interrupts (`IXGBE_FLAG_MSIX_ENABLED`,
/// `IXGBE_FLAG_MSI_ENABLED`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntMode {
    /// INTx, shared: an `EICR` of zero is "not ours".
    Legacy,
    /// MSI.
    Msi,
    /// MSI-X: one vector per queue vector, the last for other causes.
    MsiX,
}

/// Which queue cause an `IVAR` byte routes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Receive (`direction` 0).
    Rx,
    /// Transmit (`direction` 1).
    Tx,
}

/// Where a cause's vector byte lives (`ixgbe_set_ivar()`'s register and
/// `index`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IvarEntry {
    /// `IVAR(queue >> 1)` or `IVAR_MISC`.
    pub reg: Reg<u32>,
    /// Bit offset of the byte (0, 8, 16 or 24).
    pub shift: u8,
}

/// `ixgbe_set_ivar()` on 82599 and later for queue `queue` (0..128).
#[inline]
#[must_use]
pub const fn ivar_entry(queue: u8, dir: Direction) -> IvarEntry {
    let d = match dir {
        Direction::Rx => 0,
        Direction::Tx => 1,
    };
    IvarEntry {
        reg: ivar((queue >> 1) as usize),
        shift: 16 * (queue & 1) + 8 * d,
    }
}

/// `ixgbe_set_ivar(adapter, -1, cause, vector)`: the "other causes" byte
/// in `IVAR_MISC` (`cause` 1 is what Linux routes; 0 is the TCP timer).
#[inline]
#[must_use]
pub const fn ivar_misc_entry(cause: u8) -> IvarEntry {
    IvarEntry {
        reg: IVAR_MISC,
        shift: (cause & 1) * 8,
    }
}

/// Replace the byte at `entry` with `vector | IXGBE_IVAR_ALLOC_VAL`.
#[inline]
pub fn write_ivar<M: Mmio>(mmio: &M, entry: IvarEntry, vector: u8) {
    mmio.modify(entry.reg, |v: u32| {
        (v & !(0xFF << entry.shift)) | (u32::from(vector | IVAR_ALLOC_VAL) << entry.shift)
    });
}

/// The vector an `IVAR` word holds at `shift`, if allocated (models).
#[inline]
#[must_use]
pub const fn ivar_vector(word: u32, shift: u8) -> Option<u8> {
    let b = (word >> shift) as u8;
    if b & IVAR_ALLOC_VAL != 0 {
        Some(b & 0x3F)
    } else {
        None
    }
}

/// `ixgbe_write_eitr()` on 82599 and later: the interval bits, with
/// `CNT_WDIS` "to not clear the timer bits and cause an immediate
/// assertion of the interrupt".
#[inline]
#[must_use]
pub const fn eitr_value(itr: u32) -> u32 {
    (itr & MAX_EITR) | EITR_CNT_WDIS
}

/// `IXGBE_20K_ITR`: the initial Rx interval (`ixgbe_alloc_q_vector()`).
pub const ITR_20K: u32 = 200;
/// `IXGBE_12K_ITR`: the initial Tx-only interval.
pub const ITR_12K: u32 = 336;
/// `IXGBE_100K_ITR`.
pub const ITR_100K: u32 = 40;
/// The "other causes" vector's `EITR` (`ixgbe_configure_msix()`: 1950).
pub const OTHER_EITR: u32 = 1950;

/// `ixgbe_configure_msix()`'s `EIAC`: every enable bit but the ones the
/// other-causes handler clears by hand (`OTHER`, `MAILBOX`, `LSC`).
pub const EIAC_MSIX: u32 = eicr::ENABLE_MASK & !(eicr::OTHER | eicr::MAILBOX | eicr::LSC);

/// `ixgbe_irq_enable()`'s non-queue mask for a MAC: the default causes
/// without the queues, the MAC's extras (SDP pins, ECC, mailbox, firmware
/// events), and `LSC` unless a link update is pending.
#[inline]
#[must_use]
pub const fn eims_other_causes(extra: u32, lsc: bool) -> u32 {
    let mut m = (eicr::ENABLE_MASK & !eicr::RTX_QUEUE) | extra;
    if !lsc {
        m &= !eicr::LSC;
    }
    m
}

/// What an `EICR` read means to the driver (the branches of
/// `ixgbe_intr()` and `ixgbe_msix_other()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IrqEvents {
    /// Any cause at all (zero on a shared legacy line: not ours).
    pub asserted: bool,
    /// Queue causes 0..15 (`IXGBE_EICR_RTX_QUEUE`): the vectors to poll.
    pub queues: u16,
    /// Link status change: run the watchdog (`ixgbe_check_lsc()`).
    pub link_change: bool,
    /// ECC error: "initiating reset" (`__IXGBE_RESET_REQUESTED`).
    pub reset_required: bool,
    /// A module was plugged or pulled (82599 `SDP1`/X550EM `SDP0`): look
    /// for it (`IXGBE_FLAG2_SFP_NEEDS_RESET`).
    pub module_change: bool,
    /// The multispeed fibre pin (82599 `SDP2`): reconfigure the link.
    pub multispeed: bool,
    /// Firmware event (`IXGBE_EICR_FW_EVENT`).
    pub fw_event: bool,
    /// VF mailbox (`IXGBE_EICR_MAILBOX`).
    pub mailbox: bool,
    /// Thermal sensor (`IXGBE_EICR_TS`).
    pub thermal: bool,
    /// The raw value.
    pub raw: u32,
}

/// Decode an `EICR` value for `mac`.
#[inline]
#[must_use]
pub const fn decode_eicr(v: u32, mac: MacType) -> IrqEvents {
    let (module, multispeed) = match mac {
        MacType::I82599 => (eicr::GPI_SDP1_8259X, eicr::GPI_SDP2_8259X),
        MacType::X550EmX | MacType::X550EmA => (eicr::GPI_SDP0_X540, 0),
        MacType::X540 | MacType::X550 => (0, 0),
    };
    IrqEvents {
        asserted: v != 0,
        queues: (v & eicr::RTX_QUEUE) as u16,
        link_change: v & eicr::LSC != 0,
        reset_required: v & eicr::ECC != 0,
        module_change: v & module != 0,
        multispeed: v & multispeed != 0,
        fw_event: v & eicr::FW_EVENT != 0,
        mailbox: v & eicr::MAILBOX != 0,
        thermal: v & eicr::TS != 0 && !matches!(mac, MacType::I82599),
        raw: v,
    }
}

/// The interrupt context's view of the device: BAR0, the interrupt mode
/// and the MAC, fixed at attach. `take_irq` reads and acknowledges the
/// causes and returns plain data; it takes no `hal`, so it cannot wait,
/// log or format, and holds none of the controller's state, so it runs
/// while a control operation holds the [`Controller`](crate::ctrl::Controller).
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    mode: IntMode,
    mac: MacType,
    other: u32,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle over `regs` for interrupts wired as `mode`; `other` is the
    /// non-queue `EIMS` mask to re-arm with.
    pub const fn new(regs: M, mode: IntMode, mac: MacType, other: u32) -> Self {
        Self {
            regs,
            mode,
            mac,
            other,
        }
    }

    /// The top of `ixgbe_intr()` (legacy, MSI): mask everything ("silicon
    /// errata #26 on 82598"), read `EICR` (clearing it; `EIAM` auto-masks
    /// the queue causes). With MSI-X, the top of `ixgbe_msix_other()`:
    /// read the causes through `EICS` (the clear-by-write errata
    /// workaround), keep the non-queue ones and clear them in `EICR`. A
    /// link change masks `LSC` until the watchdog has looked
    /// (`ixgbe_check_lsc()`); an ECC error is acknowledged.
    #[inline]
    pub fn take_irq(&self) -> IrqEvents {
        let v = if self.mode == IntMode::MsiX {
            let v = self.regs.read(EICS) & 0xFFFF_0000;
            self.regs.write(EICR, v);
            v
        } else {
            self.regs.write(EIMC, eicr::CLEAR_MASK);
            self.regs.read(EICR)
        };
        let ev = decode_eicr(v, self.mac);
        if ev.link_change {
            self.regs.write(EIMC, eicr::LSC);
        }
        if ev.reset_required && self.mode != IntMode::MsiX {
            self.regs.write(EICR, eicr::ECC);
        }
        ev
    }

    /// Re-arm after `take_irq`: the non-queue causes (`ixgbe_irq_enable(..,
    /// false, false)`, `LSC` excluded while a link update is pending:
    /// pass `lsc` from [`Controller::lsc_armed`](crate::ctrl::Controller::lsc_armed)).
    #[inline]
    pub fn rearm_other(&self, lsc: bool) {
        let m = if lsc {
            self.other
        } else {
            self.other & !eicr::LSC
        };
        self.regs.write(EIMS, m);
    }

    /// Re-arm queue vectors after their poll (`ixgbe_irq_enable_queues()`):
    /// `qmask` bit `v` is vector `v`.
    #[inline]
    pub fn rearm_queues(&self, qmask: u64) {
        let lo = qmask as u32;
        let hi = (qmask >> 32) as u32;
        if lo != 0 {
            self.regs.write(eims_ex(0), lo);
        }
        if hi != 0 {
            self.regs.write(eims_ex(1), hi);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ivar_layout_follows_ixgbe_set_ivar() {
        let e = ivar_entry(0, Direction::Rx);
        assert_eq!((e.reg.offset, e.shift), (0x900, 0));
        let e = ivar_entry(0, Direction::Tx);
        assert_eq!((e.reg.offset, e.shift), (0x900, 8));
        let e = ivar_entry(5, Direction::Rx);
        assert_eq!((e.reg.offset, e.shift), (0x908, 16));
        let e = ivar_entry(5, Direction::Tx);
        assert_eq!((e.reg.offset, e.shift), (0x908, 24));
        assert_eq!(ivar_misc_entry(1).shift, 8);
        let m = hw::ArrayMmio::<0x400>::new();
        write_ivar(&m, ivar_entry(5, Direction::Tx), 3);
        write_ivar(&m, ivar_entry(5, Direction::Rx), 2);
        assert_eq!(m.word(0x908), 0x8382_0000);
        assert_eq!(ivar_vector(0x8382_0000, 24), Some(3));
        assert_eq!(ivar_vector(0x0382_0000, 24), None);
        assert_eq!(eitr_value(ITR_20K), 0xC8 | 0x8000_0000);
        assert_eq!(EIAC_MSIX, 0x4000_FFFF);
    }

    #[test]
    fn eicr_decode_per_mac() {
        let ev = decode_eicr(eicr::LSC | eicr::GPI_SDP1_8259X | 0x3, MacType::I82599);
        assert!(ev.link_change && ev.module_change && ev.asserted);
        assert_eq!(ev.queues, 3);
        let ev = decode_eicr(eicr::GPI_SDP1_8259X, MacType::X540);
        assert!(!ev.module_change);
        let ev = decode_eicr(eicr::GPI_SDP0_X540 | eicr::ECC, MacType::X550EmA);
        assert!(ev.module_change && ev.reset_required);
        assert!(!decode_eicr(0, MacType::X540).asserted);
        assert_eq!(eims_other_causes(0, false) & eicr::LSC, 0);
        assert_eq!(
            eims_other_causes(eicr::ECC, true),
            eicr::LSC | eicr::TCP_TIMER | eicr::OTHER | eicr::ECC
        );
    }
}
