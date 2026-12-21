//! Launch, interrupt sampling, AXI drain and completion.
//! Linux bigo_run_job, bigo_isr and bigo_wait_disabled.

use crate::{
    Controller, Dispatch, Error, Fault, Field, Invalid, Result, State, Status, Token, Wait, Work,
    ctrl::{read, status},
    regs as r,
    session::Pending,
};
use hw::{
    Barrier, Bound, Clock, Diag, DmaBuffer, Fence, Instant, Mmio, Sleep, lifecycle::enter, wait,
};
use video::{Memory, Tag};

#[derive(Debug, Clone, Copy)]
pub(crate) struct Running {
    pub job: Pending,
    since: Instant,
    status: Option<Status>,
    reason: Option<Outcome>,
}

/// Why the owner stopped the engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// Frame-ready interrupt.
    Complete,
    /// The hardware reported a fault.
    Fault,
    /// Explicit software cancellation or recovery.
    Aborted,
    /// No interrupt within the configured bound.
    TimedOut,
}

/// One quiescent job. Hardware faults are reported with the complete
/// status and bus diagnostics, as in BIGO_IOCX_PROCESS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Unique client transaction.
    pub token: Token,
    /// Opaque caller tag.
    pub tag: Tag,
    /// Direction, depth and coding mode as submitted.
    pub work: Work,
    /// Original status before acknowledgement or forced disable.
    pub status: Status,
    /// Why retirement occurred.
    pub outcome: Outcome,
    /// Last AXI read address.
    pub last_read: u32,
    /// Last AXI write address.
    pub last_write: u32,
}
impl Completion {
    /// Output is eligible for ordinary client consumption.
    pub fn successful(self) -> bool {
        self.outcome == Outcome::Complete && self.status.check().is_ok()
    }
}

/// Shared-IRQ observation. Keep notifications masked until owner dispatch.
#[derive(Debug, PartialEq, Eq)]
pub struct Irq(Status);
impl Irq {
    /// Status at top-half sampling.
    pub const fn status(&self) -> Status {
        self.0
    }
}
/// Register-only hard interrupt view.
#[derive(Clone)]
pub struct IrqHandle<M> {
    regs: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Inspect the shared line. The owner acknowledges after validating
    /// the live control register to tolerate delayed or replayed notices.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        let s = status(&self.regs)?;
        Ok(s.contains(Status::IRQ).then_some(Irq(s)))
    }
}

impl<M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    /// Clone the top-half MMIO view.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }

    pub(crate) fn start_job<H: Clock + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        plan: Dispatch,
    ) -> Result<()> {
        let initial = status(&self.regs)?;
        if !initial.idle() || initial.contains(Status::IRQ) {
            return Err(Fault::Active(initial.0).into());
        }
        let client = self.session(plan.token.id)?;
        let job = client.job.ok_or(Invalid::Dispatch)?;
        let desired = client.image[r::STAT];
        client.sync(job, true);
        h.fence(Fence::DmaWrite);
        for (i, (&field, &word)) in client
            .fields
            .fields()
            .iter()
            .zip(&*client.image)
            .enumerate()
        {
            if field != Field::Skip {
                self.regs.write(r::register(i as u16), word);
            }
        }
        let control = status(&self.regs)?;
        if !control.idle()
            || control.contains(Status::IRQ)
            || (control.0 ^ desired) & !Status::OWNED != 0
        {
            return Err(Fault::Control(control.0).into());
        }
        self.client(plan.token.id)?.demand = Some(plan.work);
        self.current = Some(Running {
            job,
            since: h.now(),
            status: None,
            reason: None,
        });
        enter(h, &mut self.state, State::Executing);
        h.fence(Fence::DmaWrite);
        self.regs
            .write(r::BIGO_REG_STAT, control.0 | Status::ENABLE.0);
        status(&self.regs)?;
        Ok(())
    }

    /// Publish the selected job after establishing the requested clock,
    /// bandwidth and optional cache routing. Re-check the snapshot to
    /// catch intervening priority or workload changes.
    #[inline]
    pub fn launch<H: Clock + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        plan: Dispatch,
    ) -> Result<Token>
    where
        D: DmaBuffer,
    {
        if self.next_job()? != Some(plan) {
            return Err(Invalid::Dispatch.into());
        }
        self.start_job(h, plan).map_err(|e| self.fail(h, e))?;
        Ok(plan.token)
    }

    fn capture<H: Clock + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        let running = self.current.ok_or(Invalid::State)?;
        let p = running.job;
        let stat = running.status.ok_or(Invalid::State)?;
        let reason = running.reason.ok_or(Invalid::State)?;
        let identity = self.identity.ok_or(Invalid::State)?;
        let c = self.clients[p.token.id.index()]
            .as_mut()
            .ok_or(Invalid::Session)?;
        h.fence(Fence::DmaRead);
        // Payload words can legitimately contain all bits set. A final
        // control-register probe guards the entire snapshot.
        for (i, word) in c.image.iter_mut().enumerate() {
            *word = self.regs.read(r::register(i as u16));
        }
        let live = status(&self.regs)?;
        if !live.idle() {
            return Err(Fault::Active(live.0).into());
        }
        if c.image[0] != identity.product || c.image[1] != identity.capabilities.0 {
            return Err(Fault::Identity.into());
        }
        c.image[r::STAT] = stat.0;
        c.sync(p, false);
        let result = Completion {
            token: p.token,
            tag: p.tag,
            work: p.work,
            status: stat,
            outcome: reason,
            last_read: c.image[r::AXI],
            last_write: c.image[r::AXI + 1],
        };
        c.job = None;
        c.done = Some(result);
        self.current = None;
        self.last = Some(h.now());
        enter(h, &mut self.state, State::Running);
        Ok(result)
    }

    fn advance<H: Clock + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Completion>> {
        let mut live = status(&self.regs)?;
        if self.state == State::Executing {
            if !live.contains(Status::IRQ) {
                return Ok(None);
            }
            let active = self.current.as_mut().ok_or(Invalid::State)?;
            active.status = Some(live);
            active.reason = Some(if live.check().is_ok() {
                Outcome::Complete
            } else {
                Outcome::Fault
            });
            active.since = h.now();
            h.fence(Fence::DmaWrite);
            self.regs
                .write(r::BIGO_REG_STAT, live.ack(self.cfg.revision));
            enter(h, &mut self.state, State::Draining);
            live = status(&self.regs)?;
        }
        if !live.idle() || live.contains(Status::IRQ) {
            return Ok(None);
        }
        self.capture(h).map(Some)
    }

    /// Consume an interrupt observation. One handler owns the hardware
    /// latch. Poll until retirement when AXI was still busy at IRQ time.
    #[inline]
    pub fn on_irq<H: Clock + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        event: Result<Option<Irq>>,
    ) -> Result<Option<Completion>> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if event.map_err(|e| self.fail(h, e))?.is_none() {
            return Ok(None);
        }
        self.poll(h)
    }

    /// Advance at most one job without waiting.
    #[inline]
    pub fn poll<H: Clock + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
    ) -> Result<Option<Completion>> {
        match self.state {
            State::Executing | State::Draining => self.advance(h).map_err(|e| self.fail(h, e)),
            State::Running => Ok(None),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }

    fn remaining(&self, now: Instant, bound: Bound) -> Result<Bound> {
        let s = self.current.ok_or(Invalid::State)?;
        Ok(bound.with_limit(bound.limit.saturating_sub(now.since(s.since))))
    }

    async fn cancel_running<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        reason: Outcome,
    ) -> Result<Completion> {
        let prior = status(&self.regs)?;
        let active = self.current.as_mut().ok_or(Invalid::State)?;
        active.status.get_or_insert(prior);
        active.reason = Some(reason);
        enter(h, &mut self.state, State::Aborting);
        self.disable(h).await?;
        self.capture(h)
    }

    /// Wait for the running job. A dropped future retains the original
    /// deadlines. On a host timeout, disable the engine and keep an
    /// inspectable timeout completion if bus drain succeeds.
    pub async fn wait<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state == State::Executing {
            let bound = self.remaining(h.now(), self.cfg.timeouts.frame)?;
            let result = wait::until(h, Wait::Frame, bound, || match self.poll(h) {
                Ok(None) if self.state == State::Executing => None,
                other => Some(other),
            })
            .await;
            match result {
                Ok(Ok(Some(c))) => return Ok(c),
                Ok(Ok(None)) => {}
                Ok(Err(e)) => return Err(e),
                Err(timeout) => {
                    self.cancel_running(h, Outcome::TimedOut)
                        .await
                        .map_err(|e| self.fail(h, e))?;
                    let error = timeout.into();
                    self.fault = Some(error);
                    return Err(error);
                }
            }
        }
        if self.state != State::Draining {
            return Err(Invalid::State.into());
        }
        let bound = self.remaining(h.now(), self.cfg.timeouts.disable)?;
        wait::until(h, Wait::Idle, bound, || self.poll(h).transpose())
            .await
            .map_err(|e| self.fail(h, e.into()))?
    }

    /// Launch and wait for the selected frame.
    pub async fn execute<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        plan: Dispatch,
    ) -> Result<Completion>
    where
        D: DmaBuffer,
    {
        self.launch(h, plan)?;
        self.wait(h).await
    }

    /// Abort only the current hardware transaction. The completion is
    /// available after successful idle acknowledgement and still requires release.
    pub async fn abort<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        token: Token,
    ) -> Result<Completion> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.current() != Some(token) {
            return Err(Invalid::Token.into());
        }
        self.cancel_running(h, Outcome::Aborted)
            .await
            .map_err(|e| self.fail(h, e))
    }

    async fn quiesce<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.current.is_some() {
            self.cancel_running(h, Outcome::Aborted).await?;
        } else {
            enter(h, &mut self.state, State::Aborting);
            self.disable(h).await?;
        }
        Ok(())
    }

    /// Disable the core, reclaim the active session and preserve queued
    /// work. Also recovers a cancelled start, abort or shutdown.
    pub async fn recover<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()>
    where
        D: DmaBuffer,
    {
        self.recover_core(h).await
    }

    pub(crate) async fn recover_core<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let identity = self.identity.ok_or(Invalid::State)?;
        self.quiesce(h).await.map_err(|e| self.fail(h, e))?;
        let product = read(&self.regs, r::BIGO_REG_PRODUCT).map_err(|e| self.fail(h, e))?;
        let cfg = read(&self.regs, r::BIGO_REG_CFG).map_err(|e| self.fail(h, e))?;
        if product != identity.product || cfg != identity.capabilities.0 {
            return Err(self.fail(h, Fault::Identity.into()));
        }
        self.fault = None;
        if self.state != State::Running {
            enter(h, &mut self.state, State::Running);
        }
        Ok(())
    }

    /// Stop all DMA, remove queued work and retain completed images
    /// for collection. Keep every mapping pinned if this fails.
    pub async fn stop<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()>
    where
        D: DmaBuffer,
    {
        if self.state != State::Stopped {
            self.park(h).await?;
            self.stopped(h);
        }
        Ok(())
    }

    pub(crate) async fn park<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Stopped => return Ok(()),
            State::Attached => {}
            _ => self.quiesce(h).await.map_err(|e| self.fail(h, e))?,
        }
        Ok(())
    }

    pub(crate) fn stopped<H: Diag + ?Sized>(&mut self, h: &H) {
        self.current = None;
        for c in self.clients.iter_mut().flatten() {
            c.job = None;
        }
        self.idle_streams();
        self.identity = None;
        if self.state != State::Gone {
            enter(h, &mut self.state, State::Stopped);
        }
    }
}
