//! Exclusive image DMA ownership. Single stripes may be submitted directly.
//! Batches use a separate CDM queue with an explicit idle barrier.
use crate::{Controller, Error, Fault, Frame, Invalid, Result, State, Work};
use hw::{
    Barrier, Diag, DmaBuffer, Fence, Mmio, Segment,
    dma::memory::{Memory, Protected},
    lifecycle::enter,
};

/// Submission identity. A lease covers both complete DMA arenas.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Job {
    serial: u64,
    input: u32,
    output: u32,
    dispatched: bool,
}
impl Job {
    /// Monotonic within one controller across resets.
    #[must_use]
    pub const fn serial(self) -> u64 {
        self.serial
    }
    /// Whether completion requires [`Controller::finish_cdm`].
    #[must_use]
    pub const fn dispatched(self) -> bool {
        self.dispatched
    }
}

impl<M: Mmio, D: Memory, O: Memory> Controller<M, D, O> {
    /// Current lease, including a completed output awaiting release.
    #[must_use]
    pub const fn job(&self) -> Option<Job> {
        self.job
    }

    #[inline]
    fn free(&self) -> Result<()> {
        self.ready()?;
        if self.job.is_some() {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }
    #[inline]
    fn next(&self, dispatched: bool) -> Result<Job> {
        self.free()?;
        Ok(Job {
            serial: self.serial.checked_add(1).ok_or(Invalid::Exhausted)?,
            input: self.layout.input,
            output: self.layout.output,
            dispatched,
        })
    }
    #[inline]
    fn matches(&self, j: Job) -> Result<()> {
        if self.state() == State::Gone {
            return Err(Error::Gone);
        }
        if self.job != Some(j) {
            return Err(Invalid::Job.into());
        }
        Ok(())
    }
    /// Update input before dispatch. Previously submitted work must have
    /// completed and its output must have been released.
    #[inline]
    pub fn write_input(&mut self, offset: usize, data: &[u8]) -> Result<()>
    where
        D: DmaBuffer,
    {
        self.free()?;
        if offset
            .checked_add(data.len())
            .is_none_or(|end| end > self.input.len())
        {
            return Err(Invalid::Buffer.into());
        }
        self.input.write_bytes(offset, data);
        Ok(())
    }
    #[inline]
    fn publish<B: Barrier + ?Sized>(&self, b: &B) {
        self.input.clean(0, self.input.bytes());
        self.output.clean(0, self.output.bytes());
        b.fence(Fence::DmaWrite);
    }
    #[inline]
    fn claim(&mut self, j: Job) {
        self.serial = j.serial;
        self.job = Some(j);
        self.direct = 0;
        self.done = false;
        self.dispatching = j.dispatched;
    }

    /// Start a single stripe directly. Requires one full-frame stripe with
    /// no DMI tables. Validation precedes publication and the GO write.
    #[inline]
    pub fn submit<H: Barrier + Diag + ?Sized>(&mut self, h: &H, frame: Frame<'_>) -> Result<Job> {
        let job = self.next(false)?;
        let stripe = frame.direct(self.layout)?;
        self.poll(h)?;
        self.publish(h);
        self.claim(job);
        frame.write(self.layout, stripe, |reg, value| {
            self.regs.write(reg, value);
        });
        Ok(job)
    }

    /// Build and publish one CDM list with a final wait for IDLE. The
    /// callback must copy the list into the dispatcher and retain DMI
    /// uploads until the dispatcher retires it. Return a callback error
    /// only if nothing was submitted. Such an error releases the lease.
    #[inline]
    pub fn submit_cdm<H: Barrier + Diag + ?Sized, T, E>(
        &mut self,
        h: &H,
        work: Work<'_>,
        words: &mut [u32],
        dispatch: impl FnOnce(&[u32]) -> core::result::Result<T, E>,
    ) -> Result<core::result::Result<(Job, T), E>> {
        let job = self.next(true)?;
        let used = work.encode(self.layout, self.cfg.cdm_base, words)?;
        self.poll(h)?;
        self.publish(h);
        self.claim(job);
        Ok(match dispatch(&words[..used]) {
            Ok(ticket) => Ok((job, ticket)),
            Err(e) => {
                self.job = None;
                self.dispatching = false;
                Err(e)
            }
        })
    }

    /// Confirm successful completion of the matching dispatcher ticket.
    /// Its list ends with a composite idle wait. Drain queued OPE IRQ
    /// snapshots before this call. A last hardware poll checks for faults.
    #[inline]
    pub fn finish_cdm<H: Diag + ?Sized>(&mut self, h: &H, job: Job) -> Result<()> {
        self.matches(job)?;
        if !self.dispatching {
            return Err(Invalid::Job.into());
        }
        self.dispatching = false;
        if self.state() == State::Failed {
            return Err(self
                .last
                .as_ref()
                .and_then(crate::Irq::fault)
                .unwrap_or(Fault::Dispatch)
                .into());
        }
        self.poll(h)?;
        self.done = true;
        Ok(())
    }

    /// Report that a dispatcher job was aborted externally and cannot
    /// issue any more writes. The image engine must now be reset before
    /// either buffer may be reused.
    #[inline]
    pub fn abort_cdm<H: Diag + ?Sized>(&mut self, h: &H, job: Job) -> Result<()> {
        self.matches(job)?;
        if !self.dispatching {
            return Err(Invalid::Job.into());
        }
        self.dispatching = false;
        self.mask();
        enter(h, &mut self.state, State::Failed);
        Ok(())
    }

    /// Whether this lease has completed successfully.
    #[inline]
    pub fn completed(&self, job: Job) -> Result<bool> {
        self.matches(job)?;
        self.ready()?;
        Ok(self.done)
    }
    #[inline]
    fn owned(&self, job: Job) -> Result<()> {
        if !self.completed(job)? {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }

    /// Synchronize and expose the complete output arena to a downstream
    /// consumer. Finish all use of the returned segment before release.
    #[inline]
    pub fn output<B: Barrier + ?Sized>(&self, b: &B, job: Job) -> Result<Segment> {
        self.owned(job)?;
        b.fence(Fence::DmaRead);
        self.output.invalidate(0, self.output.bytes());
        Ok(Segment {
            addr: self.output.iova(),
            len: self.output.bytes() as u32,
        })
    }
    /// Borrow a completed device-only output for an authorized downstream
    /// reader. Stop the reader before retiring the loan.
    pub fn protected_view(
        &mut self,
        b: &(impl Barrier + ?Sized),
        job: Job,
    ) -> Result<Protected<&Self>> {
        if !self.layout.is_protected() {
            return Err(Invalid::Protection.into());
        }
        let span = self.output(b, job)?;
        Ok(Protected::new(self, span))
    }
    /// Read a range of completed output. The caller knows the programmed
    /// regions and must ignore interline padding and untouched planes.
    #[inline]
    pub fn read_output<B: Barrier + ?Sized>(
        &self,
        b: &B,
        job: Job,
        offset: usize,
        dst: &mut [u8],
    ) -> Result<()>
    where
        O: DmaBuffer,
    {
        self.owned(job)?;
        if offset
            .checked_add(dst.len())
            .is_none_or(|end| end > self.output.len())
        {
            return Err(Invalid::Buffer.into());
        }
        b.fence(Fence::DmaRead);
        self.output.sync_for_cpu(offset, dst.len());
        self.output.read_bytes(offset, dst);
        Ok(())
    }
    /// Return a completed lease to the free pool.
    #[inline]
    pub fn release(&mut self, job: Job) -> Result<()> {
        self.owned(job)?;
        self.job = None;
        self.done = false;
        Ok(())
    }
}
