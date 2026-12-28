//! Pause, flush and configuration. Linux `cam_hw_cdm_reset_hw`,
//! `cam_hw_cdm_init`, `cam_hw_cdm_wait_for_bl_fifo` and
//! `cam_hw_cdm_deinit`.
use crate::{
    Config, Error, Fault, Fifo, Invalid, Result, Status, Ticket, Unsupported, Wait, queue::Queue,
    regs as r, wire,
};
use hw::{Diag, DmaBuffer, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// Dispatcher lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No hardware touched.
    Attached,
    /// Paused or awaiting reset acknowledgments.
    Resetting,
    /// FIFO configuration checked.
    Configured,
    /// Dispatching lists.
    Running,
    /// Flushed and masked.
    Stopped,
    /// Commands and mappings retained for recovery.
    Failed,
    /// Device disconnected.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Resetting=>Reset,Configured=>Configured,Running=>Running,Stopped=>Stopped,
    Failed=>Failed,Gone=>Failed,
}}

/// Exclusive owner of the MMIO and DMA command rings.
pub struct Controller<M, D> {
    pub(crate) regs: M,
    pub(crate) arena: D,
    pub(crate) base: u32,
    pub(crate) bytes: usize,
    pub(crate) cfg: Config,
    pub(crate) generation: u64,
    pub(crate) queues: [Queue; 4],
    state: State,
    version: Option<u32>,
}

#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Check the arena without hardware accesses. Each FIFO has fixed
    /// slots and keeps one free entry to distinguish full from empty.
    pub fn new(regs: M, arena: D, cfg: Config) -> Result<Self> {
        let bytes = cfg.bytes()?;
        if arena.len() < bytes {
            return Err(Invalid::Buffer.into());
        }
        let base = wire::address(arena.bus_addr().0, bytes)?;
        Ok(Self {
            regs,
            arena,
            base,
            bytes,
            queues: Queue::allocate(&cfg),
            cfg,
            generation: 0,
            state: State::Attached,
            version: None,
        })
    }
    /// Initial parameters.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Last observed revision.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Recover the command arena after a successful stop or external
    /// isolation of a disconnected device.
    pub fn into_buffers(self) -> D {
        self.arena
    }
    #[inline]
    pub(crate) fn ready(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        if e == Error::Gone {
            enter(h, &mut self.state, State::Gone);
        } else {
            if self.version.is_some_and(r::known) {
                self.regs.write(r::CORE_EN, 3);
                for f in Fifo::ALL {
                    self.regs.write(f.reg(r::IRQ_MASK), 0);
                }
            }
            enter(h, &mut self.state, State::Failed);
        }
        e
    }
    fn setup(&self, r: Reg<u32>, v: u32, mask: u32) -> Result<()> {
        self.regs.write(r, v);
        if (read(&self.regs, r)? ^ v) & mask != 0 {
            return Err(Fault::Readback(r.offset).into());
        }
        Ok(())
    }
    fn reset_done(&self) -> Result<bool> {
        let mut done = true;
        for f in Fifo::ALL {
            let status = Status(read(&self.regs, f.reg(r::IRQ_STATUS))?);
            if status.intersects(Status::ERRORS) {
                return Err(Fault::Interrupt {
                    fifo: f as u8,
                    status: status.0,
                }
                .into());
            }
            done &= status.intersects(Status::RESET);
        }
        Ok(done)
    }
    fn clear(&self) {
        for f in Fifo::ALL {
            self.regs
                .write(f.reg(r::IRQ_CLEAR), Status::DEFAULT.0 | Status::DONE.0);
        }
        self.regs.write(r::IRQ_CLEAR_CMD, 1);
    }
    /// Wait for the pause to take effect. As in Linux
    /// `cam_hw_cdm_pause_core` a core that never acknowledges is reset
    /// all the same, because the reset is the way out of a hung list.
    async fn paused<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        let bound = self.cfg.timeouts.paused;
        match wait::until(h, Wait::Pause, bound, || {
            match read(&self.regs, r::CORE_STATUS) {
                Ok(v) if v & r::PAUSED == 0 => None,
                v => Some(v),
            }
        })
        .await
        {
            Ok(v) => v.map(drop),
            Err(_) => Ok(()),
        }
    }
    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H, run: bool) -> Result<()> {
        let version = read(&self.regs, r::HW_VERSION)?;
        self.version = Some(version);
        if !r::known(version) {
            return Err(Unsupported::Version(version).into());
        }
        let generation = self.generation.checked_add(1).ok_or(Invalid::Exhausted)?;
        enter(h, &mut self.state, State::Resetting);
        self.regs.write(r::CORE_EN, 3);
        if r::reports_pause(version) {
            self.paused(h).await?;
        }
        wait::delay(h, self.cfg.timeouts.pause).await;
        self.clear();
        for f in Fifo::ALL {
            self.regs.write(f.reg(r::IRQ_MASK), Status::DEFAULT.0);
        }
        self.regs.write(r::RST_CMD, self.cfg.reset());
        wait::until(h, Wait::Reset, self.cfg.timeouts.reset, || {
            match self.reset_done() {
                Ok(false) => None,
                v => Some(v),
            }
        })
        .await??;
        self.clear();
        self.queues = Queue::allocate(&self.cfg);
        self.generation = generation;
        if run {
            self.setup(r::CORE_CFG, self.cfg.core(), 0x0ff3_011f)?;
            for f in Fifo::ALL {
                let depth = self.cfg.depths[f as usize];
                self.setup(f.reg(r::BL_FIFO_CFG), u32::from(depth) << 16, 0x01ff_0000)?;
                self.regs.write(
                    f.reg(r::IRQ_MASK),
                    if depth > 0 { Status::DEFAULT.0 } else { 0 },
                );
            }
            enter(h, &mut self.state, State::Configured);
            self.setup(r::CORE_EN, 1, 3)?;
            enter(h, &mut self.state, State::Running);
        } else {
            for f in Fifo::ALL {
                self.regs.write(f.reg(r::IRQ_MASK), 0);
            }
            self.setup(r::CORE_EN, 3, 3)?;
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }
    /// Reset and enable all allocated contexts.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        self.reset(h, true).await.map_err(|e| self.fail(h, e))
    }
    /// Abort work on all contexts and reconfigure from scratch. A
    /// successful reset invalidates old tickets and releases DMA ownership.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.reset(h, true).await.map_err(|e| self.fail(h, e))
    }
    /// Abort, reset and mask interrupts. Use [`Self::drain`] first to
    /// finish pending work. Retry after cancelling an interrupted reset.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => {
                enter(h, &mut self.state, State::Stopped);
                Ok(())
            }
            State::Gone => Err(Error::Gone),
            _ => self.reset(h, false).await.map_err(|e| self.fail(h, e)),
        }
    }
    async fn progress<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        site: Wait,
        done: impl Fn(&Self) -> Result<bool>,
    ) -> Result<()> {
        self.ready()?;
        if done(self)? {
            return Ok(());
        }
        wait::until(h, site, self.cfg.timeouts.list, || {
            let r = self.poll(h).and_then(|_| done(self));
            match r {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Poll to a ticket's retirement. Timeout leaves ownership unchanged.
    pub async fn wait<H: Sleep + Diag + ?Sized>(&mut self, h: &H, t: Ticket) -> Result<()> {
        self.progress(h, Wait::Ticket, |c| c.completed(t)).await
    }
    /// Wait for room without changing the published tail.
    pub async fn wait_space<H: Sleep + Diag + ?Sized>(&mut self, h: &H, f: Fifo) -> Result<()> {
        self.progress(h, Wait::Space, |c| Ok(c.available(f)? > 0))
            .await
    }
    /// Retire all current work. Timeout leaves mappings live.
    pub async fn drain<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.progress(h, Wait::Idle, |c| Ok(c.idle())).await
    }
}
