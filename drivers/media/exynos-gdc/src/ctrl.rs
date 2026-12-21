//! Queue, DMA ownership and reset ordering.
use crate::{Config, Error, Fault, Invalid, Job, Result, error::queue, job::Command};
use blit::{Client, Engine, Pool, Ticket};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, Segment, Sleep};
use pablo_cmdq::{self as q, Frame, Irq, State};

/// Submitted frame and the storage lease the hardware has returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Retired lease.
    pub ticket: Ticket,
    /// Hardware frame identity.
    pub id: u16,
    /// Accumulated events, including frame end.
    pub events: q::Masks,
}
/// Acknowledge events without borrowing the owner.
pub struct IrqHandle<M>(q::IrqHandle<M>);
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge enabled events. No polling.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        self.0.take_irq().map_err(queue)
    }
}

/// One GDC instance with a bounded set of caller-provided mappings.
/// The engine owns at most one live command and its DMA leases.
pub struct Controller<M, D, const N: usize> {
    cfg: Config,
    control: q::Controller<M, D>,
    pool: Pool<D, N, 1>,
}
impl<M, D: DmaBuffer, const N: usize> Engine<N> for Controller<M, D, N> {
    type Buffer = D;
    #[inline]
    fn buffers(&mut self) -> Client<'_, D, N> {
        self.pool.client()
    }
    #[inline]
    fn active(&self, ticket: Ticket) -> bool {
        self.pool.active(ticket)
    }
}
impl<M: Mmio, D: DmaBuffer, const N: usize> Controller<M, D, N> {
    /// Attach without hardware access. Supply the optional loader
    /// buffer and IP register bus base together. All mappings must be
    /// disjoint and continuously accessible through stop or reset.
    pub fn new(regs: M, cfg: Config, buffers: [D; N], loader: Option<(D, u32)>) -> Result<Self> {
        let last = if cfg.revision.wide() {
            0xf_ffff_ffff
        } else {
            0xffff_ffff
        };
        let pool = Pool::new(buffers, last).map_err(Invalid::Buffer)?;
        if let Some((d, _)) = &loader {
            let len = u32::try_from(d.len()).map_err(|_| Invalid::Queue(q::Invalid::Mapping))?;
            pool.check_disjoint(Segment::new(d.bus_addr(), len))
                .map_err(Invalid::Buffer)?;
        }
        let control = q::Controller::mapped(regs, loader, cfg.queue()).map_err(queue)?;
        Ok(Self { cfg, control, pool })
    }
    /// Immutable selection and operation bounds.
    #[inline]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Queue lifecycle phase.
    #[inline]
    pub const fn state(&self) -> State {
        self.control.state()
    }
    /// In-flight storage lease. Survives timeouts, fault and removal.
    #[inline]
    pub fn pending(&self) -> Option<Ticket> {
        self.pool.ticket(0)
    }
    /// Events accumulated for the most recent submission.
    #[inline]
    pub const fn events(&self) -> q::Masks {
        self.control.events()
    }
    /// Independent top half, valid while this controller owns the device.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.control.irq_handle())
    }
    /// Check exact silicon ID, lock dispatch and reset the command engine.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.control.start(h).await.map_err(queue)
    }
    /// Validate, synchronize and publish one complete register image.
    /// If publication fails after the device is armed, inspect
    /// [Self::pending] and retain storage through reset.
    #[inline]
    pub fn submit<H: Barrier + Diag + ?Sized>(&mut self, h: &H, job: Job<'_>) -> Result<Ticket> {
        match self.state() {
            State::Running => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let mut plan = self.pool.plan(0).map_err(Invalid::Buffer)?;
        let mut command = Command::new(job, self.cfg.revision)?;
        command.bind(&mut plan)?;
        if let Some(space) = self.control.layout()
            && q::loader_bytes(&command).map_err(queue)? > space.bytes()
        {
            return Err(Invalid::Queue(q::Invalid::Space).into());
        }
        let ticket = plan.publish(h);
        if let Err(e) = self.control.submit(h, Frame::single(job.id), &command) {
            if self.control.pending().is_none() {
                self.pool.complete(h, ticket).map_err(Invalid::Buffer)?;
            }
            return Err(queue(e));
        }
        Ok(ticket)
    }
    #[inline]
    fn retire<B: Barrier + ?Sized>(&mut self, h: &B, done: q::Completion) -> Result<Completion> {
        let ticket = self.pending().ok_or(Fault::Ownership)?;
        self.pool
            .complete(h, ticket)
            .map_err(|_| Fault::Ownership)?;
        Ok(Completion {
            ticket,
            id: done.frame.id,
            events: done.events,
        })
    }
    /// Deliver an acknowledged interrupt to the serialized owner.
    #[inline]
    pub fn on_irq<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        irq: Irq,
    ) -> Result<Option<Completion>> {
        self.control
            .on_irq(h, irq)
            .map_err(queue)?
            .map(|done| self.retire(h, done))
            .transpose()
    }
    /// Acknowledge once and reclaim completed output, without sleeping.
    #[inline]
    pub fn poll<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Completion>> {
        self.control
            .poll(h)
            .map_err(queue)?
            .map(|done| self.retire(h, done))
            .transpose()
    }
    /// Wait for one frame. A dropped future or timeout keeps all leases.
    pub async fn wait<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        let done = self.control.wait(h).await.map_err(queue)?;
        self.retire(h, done)
    }
    /// Abort and restart. Return leases only after reset completes.
    pub async fn recover<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.control.recover(h).await.map_err(queue)?;
        self.pool.reset(h);
        Ok(())
    }
    /// End command dispatch, reset and reclaim all image storage.
    pub async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.control.stop(h).await.map_err(queue)?;
        self.pool.reset(h);
        Ok(())
    }
    /// Recover mappings after stop or externally confirmed quiescence.
    pub fn into_buffers(self) -> ([D; N], Option<D>) {
        (self.pool.into_buffers(), self.control.into_buffer())
    }
}
