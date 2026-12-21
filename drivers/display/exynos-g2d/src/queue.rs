//! List publication and completion by job ID.
//! linux: g2d_hw_push_task and g2d_irq_handler.
use crate::{
    Controller, Error, Fault, Invalid, Job, LAYERS, Resources, Result, Vote, Wait,
    ctrl::read,
    program::{Program, addresses},
    regs as r,
};
use blit::{Access, Ticket};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Sleep, wait};

/// One interrupt snapshot. It does not convey ownership of a slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    ids: u16,
    pending: u32,
}
impl Irq {
    /// Completed job ID mask.
    pub const fn ids(self) -> u16 {
        self.ids
    }
    /// Direct-mode flag and transfer errors.
    pub const fn status(self) -> u32 {
        self.pending
    }
    /// Named transfer errors.
    pub const fn errors(self) -> r::Interrupts {
        r::Interrupts(self.pending & r::ERROR_MASK)
    }
    fn read(m: &impl Mmio) -> Result<Self> {
        let ids = read(m, r::JOB_INT_ID)? as u16;
        let pending = read(m, r::INTC_PEND)? & r::INTERRUPTS;
        Ok(Self { ids, pending })
    }
}
/// Clone of the MMIO view for a nonblocking interrupt top half.
#[derive(Clone)]
pub struct IrqHandle<M> {
    regs: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Observe without acknowledging. Mask delivery until the owner
    /// consumes the event or runs its polling path.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        let snapshot = Irq::read(&self.regs)?;
        Ok((snapshot.ids != 0 || snapshot.pending != 0).then_some(snapshot))
    }
}

/// Named slots retired in one owner operation. Completion order can
/// differ from submission order when priorities differ.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Batch {
    ids: u16,
    tickets: [Option<Ticket>; r::JOBS],
}
impl Batch {
    /// Retired slot mask.
    pub const fn mask(&self) -> u16 {
        self.ids
    }
    /// Match both slot and generation.
    #[inline]
    pub fn contains(&self, ticket: Ticket) -> bool {
        self.tickets.get(ticket.index()) == Some(&Some(ticket))
    }
    /// All retired jobs, in numeric slot order.
    pub fn tickets(&self) -> impl Iterator<Item = Ticket> + '_ {
        self.tickets.iter().flatten().copied()
    }
}

/// Instantaneous hardware state for timeout diagnostics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// Raw FIFO status including the idle flag.
    pub fifo: u32,
    /// Queued but not yet running.
    pub queued: u16,
    /// Held by arbitration.
    pub suspended: u16,
    /// Currently executing.
    pub running: u16,
    /// Captured interrupt latches.
    pub irq: Option<Irq>,
}

pub(crate) fn header(slot: usize, priority: crate::Priority) -> u32 {
    ((priority as u32) << 4) | slot as u32
}

impl<
    M: Mmio,
    D: DmaBuffer,
    const N: usize,
    const S: usize,
    I: hw::dma::memory::Memory,
    T: smccc::Monitor,
> Controller<M, D, N, S, I, T>
{
    /// Split observation from interrupt acknowledgement and retirement.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }
    /// Inspect queue state while the owner holds power. An error in the
    /// status flags does not prevent collecting the remaining diagnostics.
    pub fn status(&self) -> Result<Status> {
        if self.state() == crate::State::Gone {
            return Err(Error::Gone);
        }
        if !self.owned {
            return Err(Invalid::State.into());
        }
        let m = &self.regs;
        let mut status = Status {
            fifo: read(m, r::FIFO_STAT)?,
            ..Status::default()
        };
        let irq = Irq::read(m)?;
        status.irq = (irq.pending != 0 || irq.ids != 0).then_some(irq);
        for i in 0..r::JOBS {
            let raw = read(m, r::JOB_STATE.at(i, 4))?;
            match raw & 3 {
                1 => status.queued |= 1 << i,
                2 => status.suspended |= 1 << i,
                3 => status.running |= 1 << i,
                _ => (),
            }
        }
        Ok(status)
    }
    fn check(&self) -> Result<()> {
        self.identity()?;
        let status = read(&self.regs, r::INTC_PEND)? & r::INTERRUPTS;
        if status != 0 {
            return Err(Fault::Status(status).into());
        }
        if read(&self.regs, r::INTEN)? & r::INTERRUPTS != r::ERROR_MASK {
            return Err(Fault::Reset.into());
        }
        Ok(())
    }
    fn preflight(&self, slot: usize) -> Result<()> {
        self.check()?;
        let ids = read(&self.regs, r::JOB_INT_ID)? as u16;
        if ids & !self.pending() != 0 {
            return Err(Fault::Sequence(u32::from(ids)).into());
        }
        self.idle_slot(slot)
    }
    fn idle_slot(&self, slot: usize) -> Result<()> {
        let value = read(&self.regs, r::JOB_STATE.at(slot, 4))? & 3;
        if value != 0 {
            return Err(Fault::Sequence(((slot as u32) << 16) | value).into());
        }
        Ok(())
    }
    /// Submit a job within the current resource reservation. Reject
    /// conflicts before publishing any image or ringing the doorbell.
    #[inline]
    pub fn submit<H: Barrier + Diag + ?Sized>(&mut self, h: &H, job: &Job<'_>) -> Result<Ticket> {
        self.running()?;
        let slot = self.pending().trailing_ones() as usize;
        if slot >= S {
            return Err(Invalid::Busy.into());
        }
        let family = self.cfg.family;
        let geometry = job.geometry(family)?;
        if !self.vote.covers(Vote::one(&self.cfg, job, &geometry)) {
            return Err(Invalid::Rate.into());
        }
        self.preflight(slot).map_err(|e| self.fail(h, e))?;
        let mut plan = self.pool.plan(slot).map_err(Invalid::Buffer)?;
        let (planes, secure_target) = plan
            .layer(job.target.storage, geometry.target, Access::Write)
            .map_err(Invalid::Buffer)?;
        let target = addresses(planes);
        let mut inputs = [[0; 4]; LAYERS];
        let mut sources = 0;
        for (i, l) in job.layers.iter().enumerate() {
            if let crate::Source::Image(img) = l.source {
                let (planes, protected) = plan
                    .layer(img.storage, geometry.sources[i], Access::Read)
                    .map_err(Invalid::Buffer)?;
                inputs[i] = addresses(planes);
                if protected {
                    sources |= 1 << i;
                }
            }
        }
        let mask = crate::security::mask(family, sources, secure_target)?;
        if self.secure.is_none() && mask != 0 {
            return Err(Invalid::Protection.into());
        }
        let program = Program {
            job,
            geometry: &geometry,
            family,
            target,
            inputs,
        };
        let count = program.write(slot, &mut self.commands)?;
        if let Some(s) = &mut self.secure {
            if let Err(e) = s.set(h, true) {
                // The list was synchronized but no address was issued.
                h.fence(Fence::DmaRead);
                self.commands.sync_for_cpu(slot * r::BYTES, r::BYTES);
                return Err(self.fail(h, e));
            }
            self.regs.write(r::JOB_LAYER_SECURE.at(slot, 8), mask);
        }
        let base = self.commands.bus_addr_at(slot * r::BYTES).0 as u32;
        let ticket = plan.publish(h);
        let m = &self.regs;
        m.write(r::JOB_HEADER, header(slot, job.priority));
        m.write(r::INTEN, r::ERROR_MASK);
        m.write(r::JOB_BASEADDR, base);
        m.write(r::JOB_SFRNUM, count);
        m.write(r::JOB_INT_ID, 1 << slot);
        h.fence(Fence::Full);
        m.write(r::JOB_PUSH, 1);
        Ok(ticket)
    }
    fn collect<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Batch> {
        // Read IDs before errors. A job that completes in between
        // appears on the next pass. Never infer success from idle alone.
        let ids = read(&self.regs, r::JOB_INT_ID)? as u16;
        self.check()?;
        if ids & !self.pending() != 0 {
            return Err(Fault::Sequence(u32::from(ids)).into());
        }
        let mut batch = Batch {
            ids,
            ..Batch::default()
        };
        if ids == 0 {
            return Ok(batch);
        }
        let mut remaining = ids;
        while remaining != 0 {
            let slot = remaining.trailing_zeros() as usize;
            self.idle_slot(slot)?;
            batch.tickets[slot] = self.pool.ticket(slot);
            remaining &= remaining - 1;
        }
        self.regs.write(r::JOB_INT_ID, u32::from(ids));
        b.fence(Fence::Full);
        if read(&self.regs, r::JOB_INT_ID)? & u32::from(ids) != 0 {
            return Err(Fault::Sequence(u32::from(ids)).into());
        }
        // Keep every affected lease pinned across a failed release.
        // A reset or independent isolation can retry it safely.
        if ids == self.pending() {
            self.unprotect(b)?;
        }
        for ticket in batch.tickets() {
            self.pool.complete(b, ticket).map_err(Invalid::Buffer)?;
            self.commands
                .sync_for_cpu(ticket.index() * r::BYTES, r::BYTES);
        }
        Ok(batch)
    }
    /// Retire completed slots and synchronize their image mappings.
    #[inline]
    pub fn poll<H: Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Batch> {
        self.running()?;
        self.collect(h).map_err(|e| self.fail(h, e))
    }
    /// Read fresh status to avoid consuming an old generation twice.
    #[inline]
    pub fn on_irq<H: Diag + Barrier + ?Sized>(&mut self, h: &H, _irq: Irq) -> Result<Batch> {
        self.poll(h)
    }
    /// Wait for one or more completions. A timeout leaves mappings held
    /// until [Self::recover], [Self::stop] or [Self::isolated].
    pub async fn wait<H: Sleep + Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Batch> {
        self.running()?;
        if self.pending() == 0 {
            return Err(Invalid::State.into());
        }
        wait::until(h, Wait::Frame, self.cfg.timeouts.frame, || {
            match self.poll(h) {
                Err(e) => Some(Err(e)),
                Ok(batch) if batch.ids != 0 => Some(Ok(batch)),
                Ok(_) => None,
            }
        })
        .await
        .map_err(|e| self.fail(h, Error::from(e)))?
    }
    /// Reserve for one stream, submit one frame and wait for its ticket.
    pub async fn run<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        job: &Job<'_>,
    ) -> Result<Ticket> {
        self.reserve(h, p, core::slice::from_ref(job)).await?;
        let ticket = self.submit(h, job)?;
        let done = self.wait(h).await?;
        if !done.contains(ticket) {
            return Err(self.fail(h, Fault::Sequence(u32::from(done.ids)).into()));
        }
        Ok(ticket)
    }
}
