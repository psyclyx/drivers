//! Interrupts (Linux `pci.c`): the three register layouts
//! (`rtw89_pci_recognize_intrs()`, `_v1()`, `_v2()` with their
//! `enable_intr`/`disable_intr` pairs), the masks
//! (`rtw89_pci_config_intr_mask()`, `_v1()`, `_v2()`), and the IRQ
//! context's [`IrqHandle`].
//!
//! Linux splits the handler in two: the hard IRQ masks everything
//! (`rtw89_pci_interrupt_handler()` → `disable_intr`), the thread reads
//! and acknowledges the status (`recognize_intrs`) and hands RX and
//! release work to NAPI, which re-enables interrupts when done.
//! [`IrqHandle::take_irq`] is the first two steps (mask, read, acknowledge)
//! and returns plain data; the owner polls the rings and calls
//! [`IrqHandle::enable`] afterwards.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use hw::Mmio;
use hw::mmio::Reg;

use crate::regs::{self, bits::*};

/// An interrupt mask/status register pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsrReg {
    /// The mask register.
    pub imr: Reg<u32>,
    /// The status register (write one to clear).
    pub isr: Reg<u32>,
}

/// Which of the two DMA status words a bit lives in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsrBits {
    /// `isrs[0]` (false) or `isrs[1]` (true).
    pub second: bool,
    /// The bits.
    pub mask: u32,
}

/// One generation's interrupt registers and what their bits mean
/// (`struct rtw89_pci_isr_def` and the `*_intrs*()` functions).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IntrLayout {
    /// The indicator register (`R_AX_PCIE_HISR00_V1`, `R_BE_PCIE_HISR`);
    /// `None` on the first AX layout.
    pub ind: Option<IsrReg>,
    /// `HIMR0`/`HISR0`: halt C2H and the firmware watchdog.
    pub halt: IsrReg,
    /// The indicator bit gating the halt read (0: always read).
    pub halt_gate: u32,
    /// The first DMA status word's registers.
    pub isr0: IsrReg,
    /// The indicator bit gating it (0: always read).
    pub isr0_gate: u32,
    /// The second DMA status word's registers.
    pub isr1: IsrReg,
    /// The indicator bit gating it (0: always read).
    pub isr1_gate: u32,
    /// v1/v2 acknowledge only nonzero words; v0 writes all three.
    pub ack_nonzero_only: bool,
    /// v2 acknowledges the indicator too.
    pub ack_ind: bool,
    /// v2 writes the indicator mask last when enabling; v1 first.
    pub ind_last: bool,
    /// The masks `disable_intr` zeroes.
    pub disable: &'static [Reg<u32>],
    /// `isr_rdu`: RX descriptors unavailable.
    pub rdu: IsrBits,
    /// `isr_halt_c2h` (in the halt word).
    pub halt_c2h: u32,
    /// `isr_wdt_timeout` (in the halt word).
    pub wdt_timeout: u32,
    /// `isr_clear_rxq`: RXQ has work.
    pub rxq: IsrBits,
    /// `isr_clear_rpq`: RPQ has work.
    pub rpq: IsrBits,
}

/// The masks one chip programs, per mode (`rtwpci->ind_intrs`,
/// `halt_c2h_intrs`, `intrs[0..2]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Masks {
    /// Indicator.
    pub ind: u32,
    /// Halt word.
    pub halt: u32,
    /// First DMA word.
    pub isr0: u32,
    /// Second DMA word.
    pub isr1: u32,
}

/// A chip's masks in normal operation and during SER recovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IntrMasks {
    /// `RTW89_PCI_INTR_MASK_NORMAL`.
    pub normal: Masks,
    /// `RTW89_PCI_INTR_MASK_RECOVERY_START` (`under_recovery`).
    pub recovery: Masks,
}

/// The first AX layout (`rtw89_pci_recognize_intrs()`): RTL8852A/B, RTL8851B.
pub const LAYOUT_AX: IntrLayout = IntrLayout {
    ind: None,
    halt: IsrReg {
        imr: regs::HIMR0,
        isr: regs::HISR0,
    },
    halt_gate: 0,
    isr0: IsrReg {
        imr: regs::PCIE_HIMR00,
        isr: regs::PCIE_HISR00,
    },
    isr0_gate: 0,
    isr1: IsrReg {
        imr: regs::PCIE_HIMR10,
        isr: regs::PCIE_HISR10,
    },
    isr1_gate: 0,
    ack_nonzero_only: false,
    ack_ind: false,
    ind_last: false,
    disable: &[regs::HIMR0, regs::PCIE_HIMR00, regs::PCIE_HIMR10],
    rdu: IsrBits {
        second: false,
        mask: B_AX_RDU_INT_EN,
    },
    halt_c2h: B_AX_HALT_C2H_INT_EN,
    wdt_timeout: B_AX_WDT_TIMEOUT_INT_EN,
    rxq: IsrBits {
        second: false,
        mask: B_AX_RXP1DMA_INT_EN | B_AX_RXDMA_INT_EN | B_AX_RDU_INT_EN,
    },
    rpq: IsrBits {
        second: false,
        mask: B_AX_RPQDMA_INT_EN | B_AX_RPQBD_FULL_INT_EN,
    },
};

/// RTL8852C (`rtw89_pci_recognize_intrs_v1()`).
pub const LAYOUT_AX_V1: IntrLayout = IntrLayout {
    ind: Some(IsrReg {
        imr: regs::PCIE_HIMR00_V1,
        isr: regs::PCIE_HISR00_V1,
    }),
    halt: IsrReg {
        imr: regs::HIMR0,
        isr: regs::HISR0,
    },
    halt_gate: B_AX_HS0ISR_IND_INT_EN,
    isr0: IsrReg {
        imr: regs::HAXI_HIMR00,
        isr: regs::HAXI_HISR00,
    },
    isr0_gate: B_AX_HCI_AXIDMA_INT_EN,
    isr1: IsrReg {
        imr: regs::HIMR1,
        isr: regs::HISR1,
    },
    isr1_gate: B_AX_HS1ISR_IND_INT_EN,
    ack_nonzero_only: true,
    ack_ind: false,
    ind_last: false,
    disable: &[regs::PCIE_HIMR00_V1],
    ..LAYOUT_AX
};

/// RTL8922A (`rtw89_pci_recognize_intrs_v2()`).
pub const LAYOUT_BE: IntrLayout = IntrLayout {
    ind: Some(IsrReg {
        imr: regs::BE_PCIE_HIMR0,
        isr: regs::BE_PCIE_HISR,
    }),
    halt: IsrReg {
        imr: regs::HIMR0,
        isr: regs::HISR0,
    },
    halt_gate: B_BE_HS0_IND_INT_EN0,
    isr0: IsrReg {
        imr: regs::BE_HAXI_HIMR00,
        isr: regs::BE_HAXI_HISR00,
    },
    isr0_gate: B_BE_HCI_AXIDMA_INT_EN0,
    isr1: IsrReg {
        imr: regs::BE_PCIE_DMA_IMR_0_V1,
        isr: regs::BE_PCIE_DMA_ISR,
    },
    isr1_gate: 0,
    ack_nonzero_only: true,
    ack_ind: true,
    ind_last: true,
    disable: &[regs::BE_PCIE_HIMR0, regs::BE_PCIE_DMA_IMR_0_V1],
    rdu: IsrBits {
        second: false,
        mask: B_BE_RDU_CH1_INT_IMR_V1 | B_BE_RDU_CH0_INT_IMR_V1,
    },
    halt_c2h: B_BE_HALT_C2H_INT_EN,
    wdt_timeout: B_BE_WDT_TIMEOUT_INT_EN,
    rxq: IsrBits {
        second: true,
        mask: B_BE_PCIE_RX_RX0P2_IMR0_V1,
    },
    rpq: IsrBits {
        second: true,
        mask: B_BE_PCIE_RX_RPQ0_IMR0_V1,
    },
};

const AX_DMA: u32 = B_AX_TXDMA_STUCK_INT_EN
    | B_AX_RXDMA_INT_EN
    | B_AX_RXP1DMA_INT_EN
    | B_AX_RPQDMA_INT_EN
    | B_AX_RXDMA_STUCK_INT_EN
    | B_AX_RDU_INT_EN
    | B_AX_RPQBD_FULL_INT_EN;

/// `rtw89_pci_config_intr_mask()` for RTL8852A/B.
pub const MASKS_AX: IntrMasks = IntrMasks {
    normal: Masks {
        ind: 0,
        halt: B_AX_HALT_C2H_INT_EN,
        isr0: AX_DMA | B_AX_HS0ISR_IND_INT_EN,
        isr1: B_AX_HC10ISR_IND_INT_EN,
    },
    recovery: Masks {
        ind: 0,
        halt: B_AX_HALT_C2H_INT_EN,
        isr0: B_AX_HS0ISR_IND_INT_EN,
        isr1: 0,
    },
};

/// `rtw89_pci_config_intr_mask()` for RTL8851B (`B_AX_HS0ISR_IND_INT_EN_WKARND`).
pub const MASKS_AX_8851B: IntrMasks = IntrMasks {
    normal: Masks {
        isr0: AX_DMA | B_AX_HS0ISR_IND_INT_EN_WKARND,
        ..MASKS_AX.normal
    },
    recovery: Masks {
        isr0: B_AX_HS0ISR_IND_INT_EN_WKARND,
        ..MASKS_AX.recovery
    },
};

/// `rtw89_pci_config_intr_mask_v1()` (RTL8852C).
pub const MASKS_AX_V1: IntrMasks = IntrMasks {
    normal: Masks {
        ind: B_AX_HCI_AXIDMA_INT_EN | B_AX_HS1ISR_IND_INT_EN | B_AX_HS0ISR_IND_INT_EN,
        halt: B_AX_HALT_C2H_INT_EN | B_AX_WDT_TIMEOUT_INT_EN,
        isr0: AX_DMA,
        isr1: B_AX_GPIO18_INT_EN,
    },
    recovery: Masks {
        ind: B_AX_HS0ISR_IND_INT_EN,
        halt: B_AX_HALT_C2H_INT_EN | B_AX_WDT_TIMEOUT_INT_EN,
        isr0: 0,
        isr1: 0,
    },
};

/// `rtw89_pci_config_intr_mask_v2()` (RTL8922A).
pub const MASKS_BE: IntrMasks = IntrMasks {
    normal: Masks {
        ind: B_BE_HCI_AXIDMA_INT_EN0 | B_BE_HS0_IND_INT_EN0,
        halt: B_BE_HALT_C2H_INT_EN | B_BE_WDT_TIMEOUT_INT_EN,
        isr0: B_BE_RDU_CH1_INT_IMR_V1 | B_BE_RDU_CH0_INT_IMR_V1,
        isr1: B_BE_PCIE_RX_RX0P2_IMR0_V1 | B_BE_PCIE_RX_RPQ0_IMR0_V1,
    },
    recovery: Masks {
        ind: B_BE_HS0_IND_INT_EN0,
        halt: B_BE_HALT_C2H_INT_EN | B_BE_WDT_TIMEOUT_INT_EN,
        isr0: 0,
        isr1: 0,
    },
};

/// Which mask set is programmed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IntrMode {
    /// Normal operation.
    #[default]
    Normal,
    /// SER in progress (`rtw89_pci_ops_recovery_start()`): DMA interrupts off.
    Recovery,
}

/// What [`IrqHandle::take_irq`] read: the status words as acknowledged,
/// and what they mean.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// The indicator word (v1/v2).
    pub ind: u32,
    /// The halt word (`halt_c2h_isrs`).
    pub halt: u32,
    /// The DMA words (`isrs[0..2]`).
    pub isrs: [u32; 2],
    /// A status register read all ones: the device is gone.
    pub gone: bool,
    /// RXQ has packets (frames, C2H): poll the RXQ ring.
    pub rxq: bool,
    /// RPQ has release reports: poll the RPQ ring.
    pub rpq: bool,
    /// RX descriptors ran out (`isr_rdu`, Linux only logs it).
    pub rdu: bool,
    /// The firmware halted with an error: read it with
    /// [`Controller::fw_error`](crate::ctrl::Controller::fw_error).
    pub fw_error: bool,
    /// The firmware watchdog fired (`MAC_AX_ERR_L2_ERR_WDT_TIMEOUT_INT`).
    pub wdt: bool,
}

impl Irq {
    /// Nothing of ours was pending (`IRQ_NONE` for a shared line).
    #[inline]
    #[must_use]
    pub const fn is_none(&self) -> bool {
        !self.gone && self.ind == 0 && self.halt == 0 && self.isrs[0] == 0 && self.isrs[1] == 0
    }
}

/// The interrupt context's handle: a register handle, the chip's layout
/// and the masks of the current mode. `Clone`; no `hal`, no driver state.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    layout: &'static IntrLayout,
    masks: &'static IntrMasks,
    mode: IntrMode,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle over `regs` for this layout and these masks.
    #[must_use]
    pub const fn new(regs: M, layout: &'static IntrLayout, masks: &'static IntrMasks) -> Self {
        Self {
            regs,
            layout,
            masks,
            mode: IntrMode::Normal,
        }
    }

    /// The same handle with the other mode's masks (what
    /// `rtw89_pci_ops_recovery_start()`/`_complete()` switch).
    #[must_use]
    pub fn with_mode(&self, mode: IntrMode) -> Self
    where
        M: Clone,
    {
        Self {
            mode,
            ..self.clone()
        }
    }

    /// The mode.
    #[inline]
    #[must_use]
    pub const fn mode(&self) -> IntrMode {
        self.mode
    }

    #[inline]
    const fn current(&self) -> &Masks {
        match self.mode {
            IntrMode::Normal => &self.masks.normal,
            IntrMode::Recovery => &self.masks.recovery,
        }
    }

    /// `disable_intr`: mask everything (the hard IRQ's first step).
    #[inline]
    pub fn disable(&self) {
        for r in self.layout.disable {
            self.regs.write(*r, 0);
        }
    }

    /// `enable_intr`: program the current mode's masks.
    #[inline]
    pub fn enable(&self) {
        let l = self.layout;
        let m = self.current();
        if let (Some(ind), false) = (l.ind, l.ind_last) {
            self.regs.write(ind.imr, m.ind);
        }
        self.regs.write(l.halt.imr, m.halt);
        self.regs.write(l.isr0.imr, m.isr0);
        self.regs.write(l.isr1.imr, m.isr1);
        if let (Some(ind), true) = (l.ind, l.ind_last) {
            self.regs.write(ind.imr, m.ind);
        }
    }

    /// The hard IRQ and the thread's recognition in one: mask, read the
    /// status under the current masks, acknowledge what was read. An
    /// all-ones read is [`Irq::gone`] (nothing acknowledged, nothing
    /// unmasked). Interrupts stay masked until the owner calls
    /// [`enable`](Self::enable) after polling the rings.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        self.disable();
        let l = self.layout;
        let m = self.current();
        let gate = |ind: u32, bit: u32| bit == 0 || ind & bit != 0;
        let mut gone = false;
        let mut read = |r: Reg<u32>, mask: u32| {
            let v = self.regs.read(r);
            if v == u32::MAX {
                gone = true;
            }
            v & mask
        };
        let ind = match l.ind {
            Some(ind) => read(ind.isr, m.ind),
            None => 0,
        };
        let halt = if gate(ind, l.halt_gate) {
            read(l.halt.isr, m.halt)
        } else {
            0
        };
        let isr0 = if gate(ind, l.isr0_gate) {
            read(l.isr0.isr, m.isr0)
        } else {
            0
        };
        let isr1 = if gate(ind, l.isr1_gate) {
            read(l.isr1.isr, m.isr1)
        } else {
            0
        };
        if gone {
            return Irq {
                gone: true,
                ..Irq::default()
            };
        }
        let ack = |r: Reg<u32>, v: u32| {
            if v != 0 || !l.ack_nonzero_only {
                self.regs.write(r, v);
            }
        };
        ack(l.halt.isr, halt);
        ack(l.isr0.isr, isr0);
        ack(l.isr1.isr, isr1);
        if let (Some(i), true) = (l.ind, l.ack_ind) {
            self.regs.write(i.isr, ind);
        }
        let isrs = [isr0, isr1];
        let has = |b: IsrBits| isrs[usize::from(b.second)] & b.mask != 0;
        Irq {
            ind,
            halt,
            isrs,
            gone: false,
            rxq: has(l.rxq),
            rpq: has(l.rpq),
            rdu: has(l.rdu),
            fw_error: halt & l.halt_c2h != 0,
            wdt: halt & l.wdt_timeout != 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn ax_take_irq_reads_masks_and_acks() {
        let regs = ArrayMmio::<{ 0x1400 / 4 }>::new();
        regs.set_word(
            regs::PCIE_HISR00.offset,
            B_AX_RXDMA_INT_EN | B_AX_RPQDMA_INT_EN | (1 << 31),
        );
        regs.set_word(regs::HISR0.offset, B_AX_HALT_C2H_INT_EN);
        let h = IrqHandle::new(&regs, &LAYOUT_AX, &MASKS_AX);
        let irq = h.take_irq();
        assert!(irq.rxq && irq.rpq && irq.fw_error && !irq.wdt && !irq.gone);
        assert_eq!(irq.isrs[0], B_AX_RXDMA_INT_EN | B_AX_RPQDMA_INT_EN);
        assert_eq!(
            regs.word(regs::PCIE_HIMR00.offset),
            0,
            "masked after take_irq"
        );
        h.enable();
        assert_eq!(regs.word(regs::PCIE_HIMR00.offset), MASKS_AX.normal.isr0);
        let r = h.with_mode(IntrMode::Recovery);
        r.enable();
        assert_eq!(regs.word(regs::PCIE_HIMR00.offset), MASKS_AX.recovery.isr0);
    }

    #[test]
    fn gone_reads_all_ones() {
        let regs = ArrayMmio::<{ 0x1400 / 4 }>::new();
        regs.set_word(regs::HISR0.offset, u32::MAX);
        let irq = IrqHandle::new(&regs, &LAYOUT_AX, &MASKS_AX).take_irq();
        assert!(irq.gone && !irq.rxq);
    }
}
