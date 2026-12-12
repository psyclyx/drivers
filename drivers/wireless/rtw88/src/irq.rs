//! Interrupts (Linux `pci.c`: `rtw_pci_init()`'s masks,
//! `rtw_pci_enable_interrupt()`, `rtw_pci_disable_interrupt()`,
//! `rtw_pci_irq_recognized()`, `rtw_pci_interrupt_handler()`,
//! `rtw_pci_interrupt_threadfn()`), and the IRQ context's [`IrqHandle`].
//!
//! Linux splits the handler in two: the hard IRQ masks everything (so a
//! new status bit raised before the write-one-to-clear cannot be lost on
//! MSI), the thread reads and acknowledges `HISR0`/`HISR1`/`HISR3`, reaps
//! the TX queues whose `DOK` bit is set, schedules NAPI for `ROK`, handles
//! `C2HCMD`, and unmasks again (without `ROK` while NAPI runs).
//! [`IrqHandle::take_irq`] is the first two steps and returns plain data;
//! the owner applies it and calls [`IrqHandle::enable`].

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use hw::Mmio;

use crate::queue::TxQueue;
use crate::regs;

/// The interrupt bits (`pci.h` `IMR_*`).
#[allow(missing_docs)]
pub mod bits {
    // IMR 0
    pub const IMR_BCNDMAINT_E: u32 = 1 << 14;
    pub const IMR_C2HCMD: u32 = 1 << 10;
    pub const IMR_HIGHDOK: u32 = 1 << 7;
    pub const IMR_MGNTDOK: u32 = 1 << 6;
    pub const IMR_BKDOK: u32 = 1 << 5;
    pub const IMR_BEDOK: u32 = 1 << 4;
    pub const IMR_VIDOK: u32 = 1 << 3;
    pub const IMR_VODOK: u32 = 1 << 2;
    pub const IMR_RDU: u32 = 1 << 1;
    pub const IMR_ROK: u32 = 1 << 0;
    // IMR 1
    pub const IMR_TXFOVW: u32 = 1 << 9;
    pub const IMR_RXFOVW: u32 = 1 << 8;
    // IMR 3
    pub const IMR_H2CDOK: u32 = 1 << 16;
}
use bits::*;

/// `rtwpci->irq_mask[]` as `rtw_pci_init()` sets it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Masks {
    /// `irq_mask[0]`.
    pub imr0: u32,
    /// `irq_mask[1]`.
    pub imr1: u32,
    /// `irq_mask[3]` (3081 parts only).
    pub imr3: u32,
}

impl Masks {
    /// Linux's masks.
    pub const LINUX: Self = Self {
        imr0: IMR_HIGHDOK
            | IMR_MGNTDOK
            | IMR_BKDOK
            | IMR_BEDOK
            | IMR_VIDOK
            | IMR_VODOK
            | IMR_ROK
            | IMR_BCNDMAINT_E
            | IMR_C2HCMD,
        imr1: IMR_TXFOVW,
        imr3: IMR_H2CDOK,
    };
}

/// What one interrupt reported, already acknowledged.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// `irq_status[0]` (masked).
    pub isr0: u32,
    /// `irq_status[1]` (masked).
    pub isr1: u32,
    /// `irq_status[3]` (masked; 0 on 8051 parts).
    pub isr3: u32,
    /// A status read returned all ones: the device is gone.
    pub gone: bool,
}

impl Irq {
    /// Did `q` consume descriptors (`IMR_*DOK`)? Reap it with
    /// [`TxRing::reclaim`](crate::tx::TxRing::reclaim).
    #[must_use]
    pub const fn tx_done(&self, q: TxQueue) -> bool {
        match q.dok() {
            Some(d) => (if d.isr3 { self.isr3 } else { self.isr0 }) & d.mask != 0,
            None => false,
        }
    }

    /// The queues to reap, as a mask of [`TxQueue::bit`]s, in the order
    /// Linux reaps them (MGMT, HI0, BE, BK, VO, VI, H2C).
    #[must_use]
    pub fn tx_queues(&self) -> u8 {
        TxQueue::ALL
            .iter()
            .filter(|q| self.tx_done(**q))
            .fold(0, |m, q| m | q.bit())
    }

    /// `IMR_ROK`: frames on the RX ring.
    #[must_use]
    pub const fn rx(&self) -> bool {
        self.isr0 & IMR_ROK != 0
    }

    /// `IMR_C2HCMD`: the firmware raised its command interrupt (a crash
    /// report; [`Controller::on_c2h_cmd`](crate::ctrl::Controller::on_c2h_cmd)).
    #[must_use]
    pub const fn c2h_cmd(&self) -> bool {
        self.isr0 & IMR_C2HCMD != 0
    }

    /// `IMR_TXFOVW`: the TX FIFO overflowed.
    #[must_use]
    pub const fn tx_overflow(&self) -> bool {
        self.isr1 & IMR_TXFOVW != 0
    }

    /// Nothing to do.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.isr0 == 0 && self.isr1 == 0 && self.isr3 == 0 && !self.gone
    }
}

/// The interrupt context's handle: a register handle and the masks,
/// fixed at attach. `Clone`; no driver state.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    masks: Masks,
    himr3: bool,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle over `regs` with `masks`; `himr3` on 3081 parts.
    pub const fn new(regs: M, masks: Masks, himr3: bool) -> Self {
        Self { regs, masks, himr3 }
    }

    /// The masks.
    #[must_use]
    pub const fn masks(&self) -> Masks {
        self.masks
    }

    /// `rtw_pci_enable_interrupt()`: unmask, without `ROK` while the RX
    /// ring is being polled (`exclude_rx`).
    pub fn enable(&self, exclude_rx: bool) {
        let rx = if exclude_rx { IMR_ROK } else { 0 };
        self.regs.write(regs::HIMR0, self.masks.imr0 & !rx);
        self.regs.write(regs::HIMR1, self.masks.imr1);
        if self.himr3 {
            self.regs.write(regs::HIMR3, self.masks.imr3);
        }
    }

    /// `rtw_pci_disable_interrupt()`: mask everything.
    pub fn disable(&self) {
        self.regs.write(regs::HIMR0, 0);
        self.regs.write(regs::HIMR1, 0);
        if self.himr3 {
            self.regs.write(regs::HIMR3, 0);
        }
    }

    /// `rtw_pci_interrupt_handler()` + `rtw_pci_irq_recognized()`: mask,
    /// read the status words, keep the bits we enabled, acknowledge them.
    /// Interrupts stay masked until [`enable`](Self::enable).
    pub fn take_irq(&self) -> Irq {
        self.disable();
        let r0 = self.regs.read(regs::HISR0);
        let r1 = self.regs.read(regs::HISR1);
        let r3 = if self.himr3 {
            self.regs.read(regs::HISR3)
        } else {
            0
        };
        if r0 == u32::MAX || r1 == u32::MAX || r3 == u32::MAX {
            return Irq {
                gone: true,
                ..Irq::default()
            };
        }
        let irq = Irq {
            isr0: r0 & self.masks.imr0,
            isr1: r1 & self.masks.imr1,
            isr3: r3 & self.masks.imr3,
            gone: false,
        };
        self.regs.write(regs::HISR0, irq.isr0);
        self.regs.write(regs::HISR1, irq.isr1);
        if self.himr3 {
            self.regs.write(regs::HISR3, irq.isr3);
        }
        irq
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn take_reads_masks_and_acknowledges() {
        let m = ArrayMmio::<0x2000>::new();
        m.write32(regs::HISR0.offset, IMR_BEDOK | IMR_ROK | (1 << 30));
        m.write32(regs::HISR3.offset, IMR_H2CDOK);
        let h = IrqHandle::new(&m, Masks::LINUX, true);
        let irq = h.take_irq();
        assert!(irq.rx() && irq.tx_done(TxQueue::Be) && irq.tx_done(TxQueue::H2c));
        assert!(!irq.tx_done(TxQueue::Vo) && !irq.c2h_cmd());
        assert_eq!(irq.isr0 & (1 << 30), 0, "unmasked bits are not ours");
        assert_eq!(irq.tx_queues(), TxQueue::Be.bit() | TxQueue::H2c.bit());
        assert_eq!(m.read32(regs::HIMR0.offset), 0, "left masked");
        h.enable(true);
        assert_eq!(m.read32(regs::HIMR0.offset), Masks::LINUX.imr0 & !IMR_ROK);
        assert_eq!(m.read32(regs::HIMR3.offset), IMR_H2CDOK);
        let none = IrqHandle::new(&m, Masks::LINUX, false);
        m.write32(regs::HISR1.offset, u32::MAX);
        assert!(none.take_irq().gone);
    }
}
