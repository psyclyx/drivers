//! Exclusive ownership, post-reset access grant and shadow dispatch.
//! Linux `is_hw_lme_enable`, `lme_hw_s_corex_init` and `lme_hw_s_cmdq`.
use crate::{
    Config, Error, Events, Fault, Invalid, Job, Resources, Result, Unsupported, Vote, Wait,
    job::Program, regs as r,
};
use blit::{Client, Engine, Pool, Ticket};
use hw::{Barrier, Diag, DmaBuffer, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// Controller phase, including cancellable transitions.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// MMIO untouched.
    Attached,
    /// Power acquisition and idle handoff.
    Starting,
    /// Reset, access grant and shadow initialization.
    Resetting,
    /// Accepts one outstanding job.
    Running,
    /// Releasing resources after quiescence.
    Stopping,
    /// No resource references remain.
    Stopped,
    /// A hardware or provider error requires teardown or recovery.
    Failed,
    /// Device removed. Hardware quiescence must be established externally.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Starting=>Handoff,Resetting=>Reset,Running=>Running,
    Stopping=>Reset,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
pub(crate) fn checked(m: &impl Mmio, reg: Reg<u32>, value: u32) -> Result<()> {
    m.write(reg, value);
    if read(m, reg)? != value {
        return Err(Fault::Readback(reg.offset).into());
    }
    Ok(())
}
fn identity(m: &impl Mmio) -> Result<()> {
    let id = read(m, r::VERSION)?;
    if id != r::IP {
        return Err(Unsupported::Version(id).into());
    }
    Ok(())
}
pub(crate) fn count(m: &impl Mmio) -> Result<u32> {
    let v = m.read(r::COUNTER);
    // The 32-bit frame count can legitimately equal the removal sentinel.
    if v == u32::MAX {
        identity(m)?;
    }
    Ok(v)
}

/// One LME register block and a pool of up to 64 mapped buffers.
pub struct Controller<M, D, const N: usize> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) pool: Pool<D, N, 1>,
    pub(crate) events: Events,
    pub(crate) expected: u32,
    state: State,
    resources: bool,
    owned: bool,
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
    /// Validate resources and 32-bit I/O virtual addresses without hardware access.
    pub fn new(regs: M, cfg: Config, buffers: [D; N]) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            regs,
            cfg,
            pool: Pool::new(buffers, u64::from(u32::MAX)).map_err(Invalid::Buffer)?,
            events: Events::NONE,
            expected: 0,
            state: State::Attached,
            resources: false,
            owned: false,
        })
    }
    /// Immutable hardware choice and bounds.
    #[inline]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Current lifecycle phase.
    #[inline]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Leased image and history mappings, including a timed-out job.
    #[inline]
    pub fn pending(&self) -> Option<Ticket> {
        self.pool.ticket(0)
    }
    /// Accumulated interrupts for the last submission.
    #[inline]
    pub const fn events(&self) -> Events {
        self.events
    }
    /// Return the original mappings. The caller must ensure quiescence first.
    pub fn into_buffers(self) -> [D; N] {
        self.pool.into_buffers()
    }
    pub(crate) fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, err: Error) -> Error {
        let phase = if err == Error::Gone {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, phase);
        err
    }
    async fn idle<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        wait::bit(
            h,
            Wait::Idle,
            &self.regs,
            r::IDLE,
            Field::bit(0),
            true,
            self.cfg.timeouts.idle,
        )
        .await?;
        if read(&self.regs, r::FULLNESS)? != 0 {
            return Err(Fault::Busy.into());
        }
        Ok(())
    }
    async fn corex<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        let m = &self.regs;
        checked(m, r::SCHEDULER, 0)?;
        for i in 0..2 {
            checked(m, r::UPDATE_TYPE.at(i, 4), u32::from(i == 0))?;
            checked(m, r::UPDATE_MODE.at(i, 4), 0)?;
            m.write(r::START.at(i, 4), 0);
        }
        checked(m, r::MULTISET, 1)?;
        checked(m, r::COREX_ENABLE, 1)?;
        m.write(r::COPY, 1);
        wait::bit(
            h,
            Wait::Corex,
            m,
            r::BUSY,
            Field::bit(0),
            false,
            self.cfg.timeouts.reset,
        )
        .await?;
        checked(m, r::PROCESSING, 1)?;
        m.write(r::INT_CLEAR, 0xffff);
        checked(m, r::INT_ENABLE, 0xffff)
    }
    async fn reset<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        run: bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Resetting);
        identity(&self.regs)?;
        checked(&self.regs, r::INT_ENABLE, 0)?;
        self.regs.write(r::RESET, 1);
        wait::bit(
            h,
            Wait::Reset,
            &self.regs,
            r::RESET,
            Field::bit(0),
            false,
            self.cfg.timeouts.reset,
        )
        .await?;
        self.idle(h).await?;
        if read(&self.regs, r::COREX_ENABLE)? != 0 {
            return Err(Fault::Readback(r::COREX_ENABLE.offset).into());
        }
        self.pool.reset(h);
        self.events = Events::NONE;
        if run {
            p.set(h, Vote::Dma).await.map_err(Fault::Resource)?;
            self.corex(h).await?;
        }
        Ok(())
    }
    /// Acquire resources, verify the version, wait for the old owner
    /// to finish, reset and enable hardware-triggered COREX copies.
    pub async fn start<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        enter(h, &mut self.state, State::Starting);
        self.resources = true;
        p.set(h, Vote::Registers)
            .await
            .map_err(|e| self.fail(h, Fault::Resource(e).into()))?;
        identity(&self.regs).map_err(|e| self.fail(h, e))?;
        self.idle(h).await.map_err(|e| self.fail(h, e))?;
        self.owned = true;
        self.reset(h, p, true).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Abort and reinitialize an owned instance. Releases leases only
    /// after reset, queue-empty and idle checks have all succeeded.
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
        self.reset(h, p, true).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn release<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.resources {
            p.set(h, Vote::Off).await.map_err(Fault::Resource)?;
            self.resources = false;
        }
        Ok(())
    }
    /// Reset and release the instance, including a cancelled start.
    pub async fn stop<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.owned {
            self.reset(h, p, false).await.map_err(|e| self.fail(h, e))?;
            self.owned = false;
        }
        enter(h, &mut self.state, State::Stopping);
        self.release(h, p).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// After removal, tell the owner that the caller has blocked the
    /// DMA master and drained all outstanding transactions. No MMIO.
    pub async fn isolated<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.state != State::Gone {
            return Err(Invalid::State.into());
        }
        self.pool.reset(h);
        self.owned = false;
        self.release(h, p).await
    }
    /// Resolve and validate the entire frame before programming the
    /// inactive bank. A failure after dispatch retains the ticket.
    #[inline]
    pub fn submit<H: Barrier + Diag + ?Sized>(&mut self, h: &H, job: Job) -> Result<Ticket> {
        self.running()?;
        match self.commit(h, job) {
            Err(e @ (Error::Device(_) | Error::Gone | Error::Unsupported(_))) => {
                Err(self.fail(h, e))
            }
            v => v,
        }
    }
    fn commit<B: Barrier + ?Sized>(&mut self, b: &B, job: Job) -> Result<Ticket> {
        let mut plan = self.pool.plan(0).map_err(Invalid::Buffer)?;
        let program = Program::bind(&mut plan, job)?;
        let m = &self.regs;
        identity(m)?;
        if read(m, r::FULLNESS)? != 0 || read(m, r::BUSY)? != 0 || read(m, r::IDLE)? != 1 {
            return Err(Fault::Busy.into());
        }
        m.write(r::INT_CLEAR, 0xffff);
        if read(m, r::INT_RAW)? != 0 {
            return Err(Fault::Busy.into());
        }
        program.program(m, self.cfg)?;
        self.expected = count(m)?.wrapping_add(1);
        self.events = Events::NONE;
        let ticket = plan.publish(b);
        // Publishing the plan flushes every lease and performs DmaWrite.
        m.write(r::DOORBELL, self.cfg.bank as u32);
        identity(m)?;
        Ok(ticket)
    }
}
