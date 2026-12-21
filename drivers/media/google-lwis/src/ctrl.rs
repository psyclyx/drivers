//! Dynamic device ownership, mask handoff and recovery.
use crate::{Bank, Block, Error, Fault, Invalid, Progress, Result, irq, regs};
use core::time::Duration;
use hw::{
    Barrier, Diag, Fence, Mmio,
    lifecycle::enter,
    time::{ms, us},
};

/// Program timing policy. Each poll carries its own caller deadline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Long poll cadence.
    pub normal: Duration,
    /// Short poll cadence.
    pub short: Duration,
    /// Upper limit for a fixed wait entry.
    pub max_wait: Duration,
}
impl Timeouts {
    /// `lwis_io_entry_poll` and `MAX_WAIT_TIME` from `lwis_io_entry.h`.
    pub const LINUX: Self = Self {
        normal: ms(1),
        short: us(10),
        max_wait: ms(1000),
    };
}
impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Device-wide integration settings.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// Device ID for hardware event composition.
    pub owner: u16,
    /// Validated and shared with cloned IRQ handles.
    pub banks: &'a [Bank<'a>],
    /// Poll cadences and fixed-wait limit.
    pub timeouts: Timeouts,
    /// Upper bound on entries plus transferred native words in a
    /// synchronous program. Zero disables [`Controller::execute_now`].
    pub event_budget: usize,
}
impl<'a> Config<'a> {
    /// Create a device with standard timing and a conservative budget
    /// for short synchronous programs. The budget is host policy.
    #[must_use]
    pub const fn new(owner: u16, banks: &'a [Bank<'a>]) -> Self {
        Self {
            owner,
            banks,
            timeouts: Timeouts::LINUX,
            event_budget: 128,
        }
    }
}

/// Driver lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Validated, no register access.
    Attached,
    /// Taking ownership of the interrupt masks.
    Enabling,
    /// Accepting programs and events.
    Running,
    /// An I/O list is in progress. A dropped worker leaves this stage.
    Executing,
    /// Mask ownership released.
    Stopped,
    /// A mask change or device probe failed.
    Failed,
    /// Device absent. Release resources after external revocation.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Enabling=>Handoff,Running=>Running,Executing=>Running,
    Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// One serialized LWIS device with caller-supplied register apertures.
pub struct Controller<'a, M, const N: usize> {
    pub(crate) blocks: [Block<M>; N],
    pub(crate) cfg: Config<'a>,
    pub(crate) enabled: &'a mut [u64],
    pub(crate) state: State,
    pub(crate) progress: Progress,
}
impl<'a, M: Mmio, const N: usize> Controller<'a, M, N> {
    /// Check every mapping and event descriptor before touching hardware.
    /// Lend one scratch word per bank for the direct enable bitmap.
    pub fn new(blocks: [Block<M>; N], storage: &'a mut [u64], cfg: Config<'a>) -> Result<Self> {
        if N > regs::MAX_BLOCKS {
            return Err(Invalid::Block(N).into());
        }
        if cfg.timeouts.normal.is_zero() || cfg.timeouts.short.is_zero() {
            return Err(Invalid::Interval.into());
        }
        let enabled = storage.get_mut(..cfg.banks.len()).ok_or(Invalid::Storage)?;
        for (i, b) in blocks.iter().enumerate() {
            b.validate(i)?;
        }
        irq::validate(&blocks, cfg.banks)?;
        enabled.fill(0);
        Ok(Self {
            blocks,
            cfg,
            enabled,
            state: State::Attached,
            progress: Progress::default(),
        })
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Caller-selected settings.
    #[must_use]
    pub const fn config(&self) -> &Config<'a> {
        &self.cfg
    }
    /// Last program's committed prefix, including after interruption.
    #[must_use]
    pub const fn progress(&self) -> Progress {
        self.progress
    }
    /// Return the block mappings after quiescing the underlying device.
    pub fn into_inner(self) -> [Block<M>; N] {
        self.blocks
    }

    #[inline]
    pub(crate) fn live(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fault<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        match e {
            Error::Gone => enter(h, &mut self.state, State::Gone),
            Error::Device(Fault::Mask { .. }) | Error::Unsupported(_) => {
                enter(h, &mut self.state, State::Failed);
            }
            _ => {}
        }
        e
    }
    pub(crate) fn probe(&self) -> Result<()> {
        for (index, b) in self.blocks.iter().enumerate() {
            b.probe(index)?;
        }
        Ok(())
    }
    fn handoff(&self, restore: bool) -> Result<()> {
        self.probe()?;
        self.apply_masks(false)?;
        irq::drain(&self.blocks, self.cfg.banks)?;
        if restore {
            self.apply_masks(true)?;
        }
        self.probe()
    }
    /// Probe guarded mappings, mask managed bits and acknowledge stale
    /// latches. Apply external clock and power votes first.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        enter(h, &mut self.state, State::Enabling);
        if let Err(e) = self.handoff(false) {
            return Err(self.fault(h, e));
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Re-probe and restore the last successfully committed subscriptions.
    /// Keep handlers drained and the image producer quiet until success.
    pub fn recover<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Failed {
            return Err(Invalid::State.into());
        }
        self.handoff(true).map_err(|e| self.fault(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Finish a cancelled I/O segment after quiescing any operations it
    /// started. Completed commands and result bytes remain committed.
    pub fn abort<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Progress> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Executing {
            return Err(Invalid::State.into());
        }
        h.fence(Fence::DmaRead);
        self.probe().map_err(|e| self.fault(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(self.progress)
    }
    /// Mask managed IRQs and retire stale reports. First stop DMA,
    /// drain handlers and close all client subscriptions.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Ok(());
        }
        self.live()?;
        if self.enabled.iter().any(|mask| *mask != 0) {
            return Err(Invalid::Busy.into());
        }
        self.handoff(false).map_err(|e| self.fault(h, e))?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
