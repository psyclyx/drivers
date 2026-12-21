//! Independent top halves for the kernel and virtual mailbox interrupts.
use crate::{Controller, Result, error::queue};
use gcip_mailbox as port;
use hw::{DmaBuffer, Mmio};

/// Queue interrupt line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    /// Kernel control replies and firmware-initiated requests.
    Control,
    /// Standard VII responses.
    User,
}
/// Snapshot of an acknowledged mailbox interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Source mailbox.
    pub line: Line,
    /// Interrupt bits in the mailbox protocol.
    pub irq: port::Irq,
}
/// MMIO-only top half, independent of all DMA views.
pub struct IrqHandle<M> {
    line: Line,
    handle: port::IrqHandle<M>,
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture only this line and acknowledge its latched status.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        Ok(self.handle.take_irq().map_err(queue)?.map(|irq| Irq {
            line: self.line,
            irq,
        }))
    }
}
impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize, const F: usize>
    Controller<M, D, J, C, F>
{
    /// Clone a register view for one installed interrupt handler.
    pub fn irq_handle(&self, line: Line) -> IrqHandle<M>
    where
        M: Clone,
    {
        let handle = match line {
            Line::Control => self.control.irq_handle(),
            Line::User => self.user.irq_handle(),
        };
        IrqHandle { line, handle }
    }
    /// Record status and report whether the caller should drain the queue.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Result<bool> {
        self.running()?;
        match irq.line {
            Line::Control => self.control.on_irq(irq.irq).map_err(queue),
            Line::User => self.user.on_irq(irq.irq).map_err(queue),
        }
    }
    /// Take auxiliary interrupt bits in control and user order.
    pub fn take_auxiliary(&mut self) -> [u32; 2] {
        [self.control.take_auxiliary(), self.user.take_auxiliary()]
    }
}
