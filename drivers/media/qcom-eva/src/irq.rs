//! Interrupt top half and the waits of the bottom half.
use crate::{
    Controller, Event, Fault, Id, Invalid, Operation, Result, Sources, Wait, ctrl::read, regs as r,
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep, wait};

/// Captured interrupt sources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Asserted bits.
    pub sources: Sources,
}
impl Irq {
    pub(crate) fn check(self) -> core::result::Result<(), Fault> {
        if self.sources.contains(Sources::WATCHDOG) {
            return Err(Fault::Watchdog);
        }
        // Linux logs a bus error and goes on. The transfer is lost, and the
        // error stays asserted until the next power-up, so stop here.
        if self
            .sources
            .intersects(Sources::CORE_NOC | Sources::CPU_NOC)
        {
            return Err(Fault::Bus(self.sources.0));
        }
        Ok(())
    }
}
/// Register view for the handler of both interrupt lines. Use it only while
/// the core has power.
pub struct IrqHandle<M> {
    regs: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture and acknowledge. Touches no memory and never waits. A
    /// watchdog or bus error stays asserted, so mask the line at the
    /// interrupt controller until [`Controller::stop`].
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        take(&self.regs)
    }
}
// linux: __core_clear_interrupt
#[inline]
pub(crate) fn take(regs: &impl Mmio) -> Result<Option<Irq>> {
    let sources = Sources(read(regs, r::INTR_STATUS)?);
    if !sources
        .intersects(Sources::MESSAGE | Sources::WATCHDOG | Sources::CORE_NOC | Sources::CPU_NOC)
    {
        return Ok(None);
    }
    regs.write(r::SOFT_CLR, 1);
    // Reach the device before the handler returns.
    read(regs, r::INTR_STATUS)?;
    Ok(Some(Irq { sources }))
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    /// Register view for the interrupt handler.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }
    /// Handle a captured interrupt, then call [`Self::drain`] until it
    /// returns `None`. After a watchdog or bus error only [`Self::stop`]
    /// helps.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, irq: Irq) -> Result<()> {
        self.running()?;
        irq.check().map_err(|e| self.fail(h, e.into()))
    }
    /// Next event of the message queue without a look at the interrupt.
    #[inline]
    pub fn drain<B: Barrier + Diag + ?Sized>(&mut self, h: &B) -> Result<Option<(Id, Event)>> {
        self.running()?;
        self.next(h).map_err(|e| self.fail(h, e))
    }
    /// Acknowledge any interrupt and return the next event. This also finds
    /// messages whose interrupt was merged with an earlier one.
    #[inline]
    pub fn poll<B: Barrier + Diag + ?Sized>(&mut self, h: &B) -> Result<Option<(Id, Event)>> {
        self.running()?;
        if let Some(irq) = take(&self.regs).map_err(|e| self.fail(h, e))? {
            self.on_irq(h, irq)?;
        }
        self.drain(h)
    }
    /// Wait for the next event. A timeout leaves all buffers where they are.
    pub async fn wait_next<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
    ) -> Result<(Id, Event)> {
        self.running()?;
        wait::until(h, Wait::Message, self.cfg.timeouts.response, || {
            self.poll(h).transpose()
        })
        .await?
    }
    /// Issue one operation and wait for its replies. Other events go to
    /// `side` in order. A timeout fails the core, since nobody knows what
    /// the firmware still uses.
    pub async fn execute<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Id,
        op: Operation,
        mut side: impl FnMut(Id, Event),
    ) -> Result<()> {
        self.issue(h, id, op)?;
        let done = wait::until(
            h,
            Wait::Command,
            self.cfg.timeouts.response,
            || match self.poll(h) {
                Err(e) => Some(Err(e)),
                Ok(None) => None,
                Ok(Some((from, event))) if from == id => match event {
                    Event::Complete(done) if done == op => Some(Ok(())),
                    Event::Failed(e) => {
                        side(from, event);
                        Some(Err(e))
                    }
                    _ => {
                        side(from, event);
                        None
                    }
                },
                Ok(Some((from, event))) => {
                    side(from, event);
                    None
                }
            },
        )
        .await;
        done.map_err(|e| self.fail(h, e.into()))?
    }
    /// Words of the message behind the latest event. Results that a function
    /// appends to its reply start after the header and the error word. Empty
    /// after [`Self::log`] or a look at an empty queue.
    pub fn message(&self) -> &[u32] {
        self.transport.message()
    }
    /// Copy one firmware log line and return its full length. The log queue
    /// never raises an interrupt.
    pub fn log<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        dst: &mut [u8],
    ) -> Result<Option<usize>> {
        self.running()?;
        self.transport
            .log(h, &self.regs, dst)
            .map_err(|e| self.fail(h, e))
    }
    /// Copy the failure text the firmware left in shared memory. Works after
    /// a watchdog too.
    pub fn failure_reason<B: Barrier + ?Sized>(&self, b: &B, dst: &mut [u8]) -> Result<usize> {
        if self.state == crate::State::Attached {
            return Err(Invalid::State.into());
        }
        Ok(self.transport.failure(b, dst))
    }
}
