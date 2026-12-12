//! The interrupt context's handle (`tg3_interrupt_tagged()`,
//! `tg3_interrupt()`, `tg3_msi()`, `tg3_msi_1shot()`,
//! `tg3_int_reenable()`, `tg3_disable_ints()`).
//!
//! The Tigon3 reports *what* happened in the status block, in host
//! memory, which the poll owner reads ([`StatusBlock`](crate::StatusBlock));
//! the interrupt only says *that* something did. So the handle is a
//! register handle and two fixed values, and its entry points are a
//! register read and a mailbox write: no `hal`, no status block, no
//! driver state.

use hw::Mmio;

use crate::regs::{
    MAILBOX_INTERRUPT_0, TG3PCI_MISC_HOST_CTRL, TG3PCI_PCISTATE, misc_host_ctrl, pcistate,
};

/// What [`IrqHandle::take_irq`] saw.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// This function asserted the line: schedule the poll (Linux
    /// `napi_schedule()`); the vector stays masked until
    /// [`IrqHandle::enable`].
    pub ours: bool,
    /// `TG3PCI_PCISTATE` read all ones: the device left the bus.
    pub gone: bool,
}

/// The interrupt context's handle: the BAR0 register handle and the masks
/// fixed at attach. `Clone`, so each vector's handler can own one.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    misc_host_ctrl: u32,
    tagged: bool,
    one_shot_msi: bool,
}

impl<M: Mmio> IrqHandle<M> {
    pub(crate) const fn new(
        regs: M,
        misc_host_ctrl: u32,
        tagged: bool,
        one_shot_msi: bool,
    ) -> Self {
        Self {
            regs,
            misc_host_ctrl,
            tagged,
            one_shot_msi,
        }
    }

    /// INTx (`tg3_interrupt_tagged()`/`tg3_interrupt()`): read
    /// `TG3PCI_PCISTATE`; all ones is [`Irq::gone`]; `INT_NOT_ACTIVE` means
    /// a shared line someone else raised (nothing written); otherwise
    /// write 1 to the interrupt mailbox ("clears PCI INTA# and
    /// chip-internal interrupt pending events" and holds further
    /// interrupts off) and report it ours.
    ///
    /// Linux reads `PCISTATE` only when the status block's tag has not
    /// moved since the last interrupt (the block is the cheaper witness);
    /// this handle does not read host memory, so it always reads the
    /// register: one extra uncached read per INTx interrupt. MSI parts
    /// use [`take_msi`](Self::take_msi) and read nothing.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let s = self.regs.read(TG3PCI_PCISTATE);
        if s == u32::MAX {
            return Irq {
                ours: false,
                gone: true,
            };
        }
        if s & pcistate::INT_NOT_ACTIVE != 0 {
            return Irq::default();
        }
        self.regs.write(MAILBOX_INTERRUPT_0, 1);
        Irq {
            ours: true,
            gone: false,
        }
    }

    /// MSI (`tg3_msi()`): "Writing any value to intr-mbox-0 clears PCI
    /// INTA# and chip-internal interrupt pending events. Writing non-zero
    /// ... tells the NIC to stop sending us irqs". On a one-shot MSI part
    /// (`tg3_msi_1shot()`) the chip masked itself and nothing is written.
    #[inline]
    pub fn take_msi(&self) -> Irq {
        if !self.one_shot_msi {
            self.regs.write(MAILBOX_INTERRUPT_0, 1);
        }
        Irq {
            ours: true,
            gone: false,
        }
    }

    /// `tg3_int_reenable()`: the poll is done with everything up to the
    /// status block's `tag` (tagged status; 0 otherwise): write `tag <<
    /// 24` to the interrupt mailbox, which unmasks the vector and makes
    /// the chip interrupt again if it has posted a newer tag.
    #[inline]
    pub fn enable(&self, tag: u8) {
        let tag = if self.tagged { u32::from(tag) } else { 0 };
        self.regs.write(MAILBOX_INTERRUPT_0, tag << 24);
    }

    /// `tg3_disable_ints()`: mask the PCI interrupt in `MISC_HOST_CTRL`
    /// and write 1 to the interrupt mailbox.
    #[inline]
    pub fn disable(&self) {
        self.regs.write(
            TG3PCI_MISC_HOST_CTRL,
            self.misc_host_ctrl | misc_host_ctrl::MASK_PCI_INT,
        );
        self.regs.write(MAILBOX_INTERRUPT_0, 1);
        let _ = self.regs.read(MAILBOX_INTERRUPT_0);
    }

    /// Tagged status (`TG3_FLAG_TAGGED_STATUS`)?
    #[inline]
    #[must_use]
    pub const fn tagged(&self) -> bool {
        self.tagged
    }
}
