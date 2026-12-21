//! System suspend coordination. linux: exynos-pm.c
//! exynos_pm_syscore_suspend and exynos_pm_syscore_resume.
//!
//! Quiesce CPU idle and external activity, stop scheduling and keep the
//! PMU, firmware counters and retention banks accessible through resume.
//! After [Controller::prepare], invoke the platform's system suspend
//! method with the host-owned physical resume vector. On an unissued or
//! rejected call, [abort](Controller::abort). Otherwise call
//! [Controller::resume] even if the interrupt arrived before power down.
use crate::{
    Banks, Cpu, Hint, Invalid, Mode, Result, SleepState, System, Timeouts,
    error::access,
    mapping::latch,
    regs::{PMU_CP_STAT, WAKEUP_INT_EN},
};
use cpuidle::exynos::{Counters, Delta, PowerStats, Route, Wake};
use hw::{Barrier, Diag, Fence, Hal, Mmio, lifecycle::enter};
use syscon::Syscon;
/// Platform-selected calibration indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Modes {
    /// Normal suspend sequence.
    pub normal: u8,
    /// Alternate sequence when retaining a PCIe link.
    pub pcie_on: Option<u8>,
}

impl Modes {
    /// Linux exynos_pm_syscore_suspend. Supply the retention vote from
    /// the registered suspend provider, or `None` if absent. The Zuma
    /// root port leaves that callback unregistered even on a live link.
    pub fn select(self, retention: Option<bool>) -> Result<Mode> {
        let id = match (self.pcie_on, retention) {
            (Some(id), Some(true)) => id,
            _ => self.normal,
        };
        Mode::from_id(id)
    }
}
/// Suspend hardware and interlocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Selected system sleep sequence.
    pub mode: Mode,
    /// Entering CPU's PMU slot.
    pub cpu: Cpu,
    /// Check the CP_PMUCAL firmware status.
    pub require_cp: bool,
    /// Calibration bounds.
    pub timeouts: Timeouts,
}

/// Wake completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report<T> {
    /// Entered the early-return sequence.
    pub early: bool,
    /// Power transitions while the AP was asleep.
    pub counts: Delta,
    /// Latched wake interrupt banks.
    pub reason: T,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Ready to prepare.
    Running,
    /// Partially installed wake masks or saved state, abort on failure.
    Arming,
    /// Wake sources and retention image ready.
    Suspended,
    /// Counter result fixed while restoring hardware.
    Returning,
    /// Clear the CPU hint and collect interrupt status.
    Clearing,
}
hw::staged! {
    State {
        Running => Running,
        Arming => Configured,
        Suspended => Stopped,
        Returning => Handoff,
        Clearing => Handoff,
    }
}
/// Owns retention storage and the before/after samples for one suspend mode.
pub struct Controller<'a> {
    cfg: Config,
    sys: System<'a>,
    state: State,
    before: Option<Counters>,
    counts: Option<Delta>,
}
impl<'a> Controller<'a> {
    /// Allocate one [Mode::words] image in caller storage.
    pub fn new(cfg: Config, storage: &'a mut [u32]) -> Result<Self> {
        if !cfg.cpu.valid() {
            return Err(Invalid::Topology.into());
        }
        Ok(Self {
            cfg,
            sys: System::new(cfg.mode, storage, cfg.timeouts)?,
            state: State::Running,
            before: None,
            counts: None,
        })
    }
    /// Current suspend phase.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Firmware, mask and calibration handoff. If this fails in
    /// [State::Arming], call [Self::abort] before a new request.
    pub fn prepare<P: Syscon + Wake>(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut P,
        h: &(impl Barrier + Diag),
        stats: &impl PowerStats,
        mask: P::Mask,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.cfg.require_cp && p.status(PMU_CP_STAT).map_err(access)? == 0 {
            return Err(Invalid::Busy.into());
        }
        self.sys.validate(b)?;
        enter(h, &mut self.state, State::Arming);
        p.arm(mask, Route::Suspend).map_err(access)?;
        self.cfg.cpu.set(p, self.cfg.mode.hint())?;
        self.sys.prepare(b, p, h)?;
        self.before = Some(stats.sample(h).map_err(access)?);
        h.fence(Fence::Full);
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    async fn restore(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        h: &impl Hal,
    ) -> Result<()> {
        if self.state == State::Returning {
            if self.sys.state() == SleepState::Running {
                // An error interrupted wake programming before CAL entry.
                for i in 0..2 {
                    latch(p, WAKEUP_INT_EN.at(i, 32), 0)?;
                }
            } else {
                self.sys
                    .resume(b, p, h, self.counts.is_none_or(|d| d.ap_down == 0))
                    .await?;
            }
            enter(h, &mut self.state, State::Clearing);
        }
        self.cfg.cpu.set(p, Hint::C1)?;
        h.fence(Fence::Full);
        Ok(())
    }
    fn complete(&mut self, h: &impl Diag) {
        self.before = None;
        self.counts = None;
        enter(h, &mut self.state, State::Running);
    }
    /// Restore after a failed preparation or an unissued suspend.
    /// Can be retried on cancellation, transport failure or PLL timeout.
    pub async fn abort(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        h: &impl Hal,
    ) -> Result<()> {
        match self.state {
            State::Arming | State::Suspended => enter(h, &mut self.state, State::Returning),
            State::Returning | State::Clearing if self.counts.is_none() => {}
            _ => return Err(Invalid::State.into()),
        }
        self.restore(b, p, h).await?;
        self.complete(h);
        Ok(())
    }
    /// Capture the first valid post-wake sample. Retries finish the
    /// original path without sampling firmware again.
    pub async fn resume<P: Syscon + Wake>(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut P,
        h: &impl Hal,
        stats: &impl PowerStats,
    ) -> Result<Report<P::Event>> {
        match self.state {
            State::Suspended => {
                let before = self.before.ok_or(Invalid::State)?;
                let after = stats.sample(h).map_err(access)?;
                self.counts = Some(after.since(before));
                enter(h, &mut self.state, State::Returning);
            }
            State::Returning | State::Clearing if self.counts.is_some() => {}
            _ => return Err(Invalid::State.into()),
        }
        let counts = self.counts.ok_or(Invalid::State)?;
        self.restore(b, p, h).await?;
        let reason = p.wake_reason().map_err(access)?;
        self.complete(h);
        Ok(Report {
            early: counts.ap_down == 0,
            counts,
            reason,
        })
    }
}
