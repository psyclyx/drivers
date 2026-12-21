//! Interrupt sampling, dispatch and bounded completion waits.
//! See mfc_core_hw_reg_api.h and mfc_core_isr.c.
//!
//! The result bank stays live until RISC2HOST_INT is cleared. A split
//! handler keeps the interrupt masked after sampling and forwards the
//! result to the serialized controller before unmasking.
use crate::{
    Command, Completion, Controller, Error, Fault, Feed, Invalid, Reason, Result, State, Status,
    Token, Wait, ctrl::read, finish::Reply, nal, regs as r, session::Pending,
};
use hw::{Barrier, Diag, Fence, Mmio, Sleep, lifecycle::enter, wait};
use video::Memory;

/// Pending firmware interrupt, awaiting bottom-half consumption.
#[derive(Debug, PartialEq, Eq)]
pub struct Irq {
    pub(crate) reason: Reason,
    pub(crate) status: Status,
}
impl Irq {
    /// RISC-to-host reason.
    pub const fn reason(&self) -> Reason {
        self.reason
    }
    /// Error and warning halves.
    pub const fn status(&self) -> Status {
        self.status
    }
}

/// Top-half view of one cloned register handle.
#[derive(Clone)]
pub struct IrqHandle<M> {
    regs: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Sample the pending condition without acknowledging the live reply.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        take(&self.regs)
    }
}

#[inline]
pub(crate) fn take(m: &impl Mmio) -> Result<Option<Irq>> {
    if read(m, r::RISC2HOST_INT)? == 0 {
        return Ok(None);
    }
    let raw = read(m, r::RISC2HOST_CMD)? & 0x1_ffff;
    let status = Status(read(m, r::ERROR_CODE)?);
    let reason = Reason::from_raw(raw).ok_or(Fault::Reply(raw))?;
    Ok(Some(Irq { reason, status }))
}
pub(crate) fn acknowledge(m: &impl Mmio) -> Result<()> {
    m.write(r::RISC2HOST_CMD, 0);
    m.write(r::RISC2HOST_INT, 0);
    read(m, r::RISC2HOST_INT)?;
    Ok(())
}

impl<M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    /// Clone the register view for the interrupt top half.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }

    fn finish<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        p: Pending,
        reason: Reason,
        status: Status,
        queued: Option<&nal::Entry>,
    ) -> Result<Completion> {
        if status.fatal() {
            return Err(Fault::Firmware(status.0).into());
        }
        let mut result = p.result(reason, status);
        if let Some(id) = p.id {
            let slot = self.index(id)?;
            let i = self.instances[slot].as_mut().ok_or(Invalid::Session)?;
            let reply = Reply {
                m: &self.regs,
                features: self.features,
                queued,
            };
            i.finish(b, p, &reply, &mut result)?;
            if p.command == Command::Close
                && i.setup.feed() != Feed::Memory
                && i.number.is_none()
                && let Some(link) = &self.route
            {
                link.disable();
            }
            if p.command == Command::Open
                && let Some(n) = i.number
                && self
                    .instances
                    .iter()
                    .flatten()
                    .filter(|v| v.number == Some(n))
                    .count()
                    != 1
            {
                return Err(Fault::Instance(u32::from(n)).into());
            }
        } else if status.error() != 0 || reason == Reason::Error {
            return Err(Fault::Firmware(status.0).into());
        }
        self.result = Some(result);
        Ok(result)
    }

    #[inline]
    fn queue_reply<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Completion>> {
        let engine = self.engine.as_mut().ok_or(Invalid::Ring)?;
        let Some((job, entry)) = engine.take(b, &self.regs)? else {
            return Ok(None);
        };
        let status = Status(entry.0[nal::ERROR_CODE]);
        self.finish(b, job, Reason::QueueDone, status, Some(&entry))
            .map(Some)
    }

    fn stopped_queue<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        let engine = self.engine.as_mut().ok_or(Invalid::Ring)?;
        self.cancelled = 0;
        for p in engine.pending() {
            let id = p.id.ok_or(Invalid::Session)?;
            let i = self
                .instances
                .get_mut(id.slot)
                .and_then(Option::as_mut)
                .ok_or(Invalid::Session)?;
            if i.generation != id.generation {
                return Err(Invalid::Session.into());
            }
            i.cancel(b, p)?;
            self.cancelled += 1;
        }
        engine.reclaim();
        engine.reset();
        Ok(())
    }

    fn dispatch<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        event: Result<Option<Irq>>,
    ) -> Result<Option<Completion>> {
        let queued = matches!(self.state, State::Queue | State::QueueStopping);
        let Some(irq) = event? else {
            return if queued {
                self.queue_reply(h)
            } else {
                Ok(None)
            };
        };
        // Reject a duplicate notification before touching the context.
        h.fence(Fence::DmaRead);
        if queued {
            if irq.status.fatal() {
                return Err(Fault::Firmware(irq.status.0).into());
            }
            match irq.reason {
                Reason::QueueDone => {
                    let result = self.queue_reply(h)?;
                    acknowledge(&self.regs)?;
                    return Ok(result);
                }
                Reason::QueueStopped if self.state == State::QueueStopping => {
                    // Keep STOP pending while returning already produced
                    // records to the client one at a time.
                    if let Some(r) = self.queue_reply(h)? {
                        return Ok(Some(r));
                    }
                    if irq.status.error() != 0 {
                        return Err(Fault::Firmware(irq.status.0).into());
                    }
                    self.stopped_queue(h)?;
                }
                Reason::Error => return Err(Fault::Firmware(irq.status.0).into()),
                _ => return Err(Fault::Reply(irq.reason as u32).into()),
            }
        }
        let p = self.direct.ok_or(Fault::Reply(irq.reason as u32))?;
        if irq.reason != Reason::Error && !p.command.accepts(irq.reason) {
            return Err(Fault::Reply(irq.reason as u32).into());
        }
        let done = self.finish(h, p, irq.reason, irq.status, None)?;
        acknowledge(&self.regs)?;
        self.direct = None;
        if p.command == Command::Sleep {
            self.regs.write(r::MFC_OFF, 1);
            // Protected suspend only completes once EL3 releases the IP.
            let state = if self.secure.is_some() {
                State::Reset
            } else {
                State::Sleeping
            };
            enter(h, &mut self.state, state);
        }
        if queued {
            enter(h, &mut self.state, State::Running);
        }
        Ok(Some(done))
    }

    /// Consume one interrupt and acknowledge the hardware. Forward both
    /// success and failure from [`IrqHandle::take_irq`]. No waiting.
    #[inline]
    pub fn on_irq<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        event: Result<Option<Irq>>,
    ) -> Result<Option<Completion>> {
        self.pollable()?;
        // A coalesced or replayed notification can carry an old
        // status, even for two commands with identical reason codes.
        // Process the live mailbox, including QueueDone → QueueStopped.
        let live = match event {
            Ok(Some(_)) => take(&self.regs),
            other => other,
        };
        self.dispatch(h, live).map_err(|e| self.fail(h, e))
    }
    fn pollable(&self) -> Result<()> {
        match self.state {
            State::Running | State::Queue | State::QueueStopping | State::Booting => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    /// Consume one completion or return `None`. When an IRQ covers
    /// several queue records, poll again until all have been consumed.
    #[inline]
    pub fn poll<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Completion>> {
        self.pollable()?;
        self.dispatch(h, take(&self.regs))
            .map_err(|e| self.fail(h, e))
    }

    async fn wait_for<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        token: Option<Token>,
    ) -> Result<Completion> {
        let what = if token.is_some() {
            Wait::Command
        } else {
            Wait::Queue
        };
        let limit = self.config.timeouts.command;
        wait::until(h, what, limit, || match self.poll(h) {
            Ok(Some(v)) if token.is_none_or(|t| v.token == t) => Some(Ok(v)),
            Ok(_) => None,
            Err(e) => Some(Err(e)),
        })
        .await
        .map_err(|e| self.fail(h, e.into()))?
    }

    /// Wait for a direct command or queue stop. A dropped wait keeps
    /// mappings pinned and the token in [`Self::pending`]. Use
    /// [`Self::wait_next`] to observe residual frames during queue stop.
    pub async fn wait<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        token: Token,
    ) -> Result<Completion> {
        self.pollable()?;
        if let Some(r) = self.result.filter(|r| r.token == token) {
            return Ok(r);
        }
        if self.pending() != Some(token) {
            return Err(Invalid::Job.into());
        }
        self.wait_for(h, Some(token)).await
    }

    /// Wait for one new completion. A timeout requires core recovery.
    pub async fn wait_next<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
    ) -> Result<Completion> {
        self.pollable()?;
        if self.direct.is_none() && self.counts().is_none_or(|c| c.outstanding() == 0) {
            return Err(Invalid::Job.into());
        }
        self.wait_for(h, None).await
    }
}
