//! Power ownership, inherited work, reset and drain.
//! linux: g2d_drv.c get_hw_version and g2d_hw_global_reset.
use crate::{
    Config, Error, Fault, Invalid, Job, Resources, Result, Unsupported, Vote, Wait, regs as r,
    security::{NoMonitor, Session},
};
use blit::{Client, Engine, Pool, Ticket};
use hw::dma::memory::Memory;
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Reg, Segment, Sleep, lifecycle::enter, wait};
use smccc::Monitor;

/// Current owner state, including cancellation points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Unpowered attachment.
    Attached,
    /// Acquiring resources and handing off the engine.
    Starting,
    /// Global reset in progress. Device mappings remain active.
    Resetting,
    /// Changing performance votes while idle.
    Configuring,
    /// Able to submit and retire work.
    Running,
    /// Power release in progress.
    Stopping,
    /// Power and DMA fully released.
    Stopped,
    /// Recovery or orderly shutdown required.
    Failed,
    /// Device removed. Independent DMA isolation is required.
    Gone,
}
hw::staged! { State{
    Attached=>Attached, Starting=>Handoff, Resetting=>Reset, Configuring=>Configured,
    Running=>Running, Stopping=>Reset, Stopped=>Stopped, Failed=>Failed, Gone=>Failed,
}}

#[inline]
pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

/// Exclusive owner of a compositor, command allocation and image pool.
/// S is the number of provisioned hardware slots, from one through 16.
/// D backs the ordinary command allocation, I the image pool. A
/// self-protecting integration also supplies a monitor T.
pub struct Controller<M, D, const N: usize, const S: usize = 16, I = D, T = NoMonitor> {
    pub(crate) regs: M,
    pub(crate) commands: D,
    pub(crate) pool: Pool<I, N, S>,
    pub(crate) secure: Option<Session<T>>,
    pub(crate) cfg: Config,
    pub(crate) vote: Vote,
    revision: Option<u32>,
    state: State,
    resources: bool,
    pub(crate) owned: bool,
}

impl<M, D, const N: usize, const S: usize, I: Memory, T> Engine<N>
    for Controller<M, D, N, S, I, T>
{
    type Buffer = I;
    #[inline]
    fn buffers(&mut self) -> Client<'_, I, N> {
        self.pool.client()
    }
    #[inline]
    fn active(&self, ticket: Ticket) -> bool {
        self.pool.active(ticket)
    }
}

impl<M: Mmio, D: DmaBuffer, const N: usize, const S: usize> Controller<M, D, N, S> {
    /// Check command partitions and disjoint mappings without touching
    /// registers or changing CPU ownership. DMA addresses are 32-bit.
    pub fn new(regs: M, cfg: Config, buffers: [D; N], commands: D) -> Result<Self> {
        Self::attach(regs, cfg, buffers, commands, None)
    }
    /// Return ordinary images and commands after stop or isolation.
    pub fn into_buffers(self) -> ([D; N], D) {
        (self.pool.into_buffers(), self.commands)
    }
}
impl<M: Mmio, D: DmaBuffer, const N: usize, const S: usize, I: Memory, T: Monitor>
    Controller<M, D, N, S, I, T>
{
    /// Self-protecting controller with an ordinary DMA list, a pool of
    /// ordinary or device-only images and an exclusive monitor binding.
    /// All protected mappings must already be authorized and coherent.
    /// The hardware is untouched until [Self::start].
    pub fn protected(
        regs: M,
        cfg: Config,
        buffers: [I; N],
        commands: D,
        monitor: T,
    ) -> Result<Self> {
        Self::attach(regs, cfg, buffers, commands, Some(Session::new(monitor)))
    }

    fn attach(
        regs: M,
        cfg: Config,
        buffers: [I; N],
        commands: D,
        secure: Option<Session<T>>,
    ) -> Result<Self> {
        cfg.validate()?;
        if !(1..=r::JOBS).contains(&S)
            || commands.len() < S * r::BYTES
            || !commands.bus_addr().is_aligned(64)
        {
            return Err(Invalid::Commands.into());
        }
        let pool = Pool::new(buffers, u64::from(u32::MAX)).map_err(Invalid::Buffer)?;
        let region = Segment::new(
            commands.bus_addr(),
            u32::try_from(commands.len()).map_err(|_| Invalid::Commands)?,
        );
        pool.check_disjoint(region).map_err(Invalid::Buffer)?;
        if region.end() > 1 << 32 {
            return Err(Invalid::Commands.into());
        }
        Ok(Self {
            regs,
            commands,
            pool,
            secure,
            cfg,
            vote: Vote::OFF,
            revision: None,
            state: State::Attached,
            resources: false,
            owned: false,
        })
    }
    /// Hardware profile and timeouts.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Last successfully committed resource request.
    pub const fn vote(&self) -> Vote {
        self.vote
    }
    /// Version from the last successful handoff.
    pub const fn revision(&self) -> Option<u32> {
        self.revision
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Occupied job ID mask.
    #[inline]
    pub const fn pending(&self) -> u16 {
        self.pool.pending() as u16
    }
    /// Outstanding ticket for an occupied job ID.
    pub fn ticket(&self, slot: usize) -> Option<Ticket> {
        self.pool.ticket(slot)
    }
    /// Return images, commands and any monitor only after successful
    /// stop, isolation with release or independent platform recovery.
    pub fn into_parts(self) -> ([I; N], D, Option<T>) {
        (
            self.pool.into_buffers(),
            self.commands,
            self.secure.map(|s| s.monitor),
        )
    }
    /// Status of the monitor grant, absent on ordinary controllers.
    pub fn protection(&self) -> Option<smccc::exynos::media::State> {
        self.secure.as_ref().map(Session::state)
    }
    pub(crate) fn unprotect<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        if let Some(s) = &mut self.secure {
            s.set(h, false)?;
        }
        Ok(())
    }

    pub(crate) fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        let state = if e == Error::Gone {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, state);
        e
    }

    pub(crate) fn identity(&self) -> Result<()> {
        if Some(read(&self.regs, r::VERSION_INFO)?) != self.revision {
            return Err(Fault::Reset.into());
        }
        Ok(())
    }
    fn reclaim<B: Barrier + ?Sized>(&mut self, b: &B) {
        let mut active = self.pending();
        self.pool.reset(b);
        while active != 0 {
            let slot = active.trailing_zeros() as usize;
            self.commands.sync_for_cpu(slot * r::BYTES, r::BYTES);
            active &= active - 1;
        }
    }
    fn quiescent(&self) -> Result<bool> {
        if read(&self.regs, r::FIFO_STAT)? & 1 == 0 {
            return Ok(false);
        }
        for i in 0..r::JOBS {
            if read(&self.regs, r::JOB_STATE.at(i, 4))? & 3 != 0 {
                return Ok(false);
            }
        }
        Ok(true)
    }
    async fn idle<H: Sleep + Diag + ?Sized>(&self, h: &H, reason: Wait) -> Result<()> {
        let bound = if reason == Wait::Reset {
            self.cfg.timeouts.reset
        } else {
            self.cfg.timeouts.idle
        };
        wait::until(h, reason, bound, || match self.quiescent() {
            Err(e) => Some(Err(e)),
            Ok(true) => Some(Ok(())),
            Ok(false) => None,
        })
        .await?
    }
    async fn reset<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        enable: bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Resetting);
        self.identity()?;
        let m = &self.regs;
        m.write(r::INTEN, 0);
        h.fence(Fence::Full);
        m.write(r::SOFT_RESET, r::RESET);
        h.fence(Fence::Full);
        self.idle(h, Wait::Reset).await?;
        m.write(r::JOB_INT_ID, u32::from(u16::MAX));
        m.write(r::INTC_PEND, r::INTERRUPTS);
        let mask = if enable { r::ERROR_MASK } else { 0 };
        m.write(r::INTEN, mask);
        h.fence(Fence::Full);
        if read(m, r::INTEN)? & r::INTERRUPTS != mask
            || read(m, r::JOB_INT_ID)? != 0
            || read(m, r::INTC_PEND)? & r::INTERRUPTS != 0
        {
            return Err(Fault::Reset.into());
        }
        self.identity()?;
        self.unprotect(h)?;
        self.reclaim(h);
        Ok(())
    }
    async fn acquire<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<u32> {
        self.resources = true;
        p.set(h, Vote::IDLE).await.map_err(Fault::Vote)?;
        self.vote = Vote::IDLE;
        let version = read(&self.regs, r::VERSION_INFO)?;
        if self.cfg.revision.is_some_and(|v| v != version) {
            return Err(Unsupported::Revision(version).into());
        }
        if self.cfg.drain {
            self.idle(h, Wait::Idle).await?;
        }
        self.revision = Some(version);
        self.owned = true;
        self.reset(h, true).await?;
        Ok(version)
    }
    /// Acquire the power and clock floor, identify and reset the engine.
    /// Use [Self::stop] after an interrupted or unsuccessful attempt.
    pub async fn start<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<u32> {
        match self.state {
            State::Attached | State::Stopped => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        enter(h, &mut self.state, State::Starting);
        let version = self.acquire(h, p).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(version)
    }
    /// Change resources while idle. Each entry describes a stream,
    /// independent of its queue depth. An empty list releases bandwidth.
    pub async fn reserve<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        streams: &[Job<'_>],
    ) -> Result<Vote> {
        self.running()?;
        if self.pending() != 0 {
            return Err(Invalid::Busy.into());
        }
        let next = Vote::calculate(&self.cfg, streams)?;
        if next == self.vote {
            return Ok(next);
        }
        enter(h, &mut self.state, State::Configuring);
        self.idle(h, Wait::Idle)
            .await
            .map_err(|e| self.fail(h, e))?;
        p.set(h, next)
            .await
            .map_err(|e| self.fail(h, Fault::Vote(e).into()))?;
        self.vote = next;
        enter(h, &mut self.state, State::Running);
        Ok(next)
    }
    /// Cancel all work, restoring the last committed vote. A successful
    /// reset is the ownership boundary for every outstanding image.
    pub async fn recover<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if !self.owned {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        p.set(h, self.vote)
            .await
            .map_err(|e| self.fail(h, Fault::Vote(e).into()))?;
        self.reset(h, true).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Abort all jobs, drain transactions and gate the engine. Safe to
    /// retry after a cancelled operation, including a partial shutdown.
    pub async fn stop<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.owned {
            self.reset(h, false).await.map_err(|e| self.fail(h, e))?;
            self.owned = false;
        }
        enter(h, &mut self.state, State::Stopping);
        self.release(h, p).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Complete teardown after surprise removal. The caller must first
    /// isolate DMA independently. This never accesses the register file.
    pub async fn isolated<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.state != State::Gone {
            return Err(Invalid::State.into());
        }
        self.unprotect(h)?;
        self.reclaim(h);
        self.owned = false;
        self.release(h, p).await
    }
    async fn release<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.resources {
            p.set(h, Vote::OFF).await.map_err(Fault::Vote)?;
            self.resources = false;
        }
        self.revision = None;
        self.vote = Vote::OFF;
        Ok(())
    }
}
