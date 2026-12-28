//! The global interrupt.
//! linux: `pci-msm.c` handle_global_irq.
use crate::{
    Controller, Result,
    ctrl::read,
    regs::parf::{self as p, Events},
};
use hw::Mmio;

/// Events the port reports.
pub(crate) const ENABLED: Events = Events(0)
    .with(Events::LINK_DOWN, 1)
    .with(Events::L1SS_TIMEOUT, 1)
    .with(Events::BRIDGE_FLUSH, 1)
    .with(Events::AER_LEGACY, 1)
    .with(Events::AER, 1);

/// Acknowledged events.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq(pub Events);
impl Irq {
    /// The link dropped. Fence DMA, then call [`Controller::recover`].
    #[must_use]
    pub fn link_down(self) -> bool {
        self.0.is_set(Events::LINK_DOWN)
    }
    /// The root port logged an error. Read its advanced error status
    /// through [`Controller::bus`] and clear it there.
    #[must_use]
    pub fn error(self) -> bool {
        self.0.is_set(Events::AER) || self.0.is_set(Events::AER_LEGACY)
    }
    /// The link stayed in an L1 substate past the armed timeout.
    #[must_use]
    pub fn idle(self) -> bool {
        self.0.is_set(Events::L1SS_TIMEOUT)
    }
}

/// Interrupt handler half. Mask and synchronize the line before the port
/// loses power or is handed over: the registers may not answer then.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    parf: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge. `None` if the line was raised by another
    /// source.
    pub fn take(&self) -> Result<Option<Irq>> {
        let mask = read(&self.parf, p::INT_MASK)?;
        let events = Events(read(&self.parf, p::INT_STATUS)?.0 & mask.0);
        if events.0 == 0 {
            return Ok(None);
        }
        self.parf.write(p::INT_CLEAR, events);
        Ok(Some(Irq(events)))
    }
}
impl<M: Mmio + Clone> Controller<'_, M> {
    /// Handler for the global interrupt. Endpoint messages go straight to
    /// the interrupt translation service and never pass here.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M> {
        IrqHandle {
            parf: self.w.parf.clone(),
        }
    }
}
