//! Bank-wide freeze, sample and restart. Linux gs-ppc.c.
use crate::{
    Counts, Error, Fault, Invalid, Result, Sample,
    regs::{
        BIT_CHVALUE, BIT_GLBCNTEN, BIT_REGVALUE, BIT_RESETALL, CCNT, CNTENC, CNTENS, PMCNT0,
        PMCNT1, PMNC,
    },
    wire::{covers, select},
};
use hw::{Clock, Diag, Instant, Mmio, lifecycle::enter};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Windows bound.
    Attached,
    /// Initializing channels.
    Starting,
    /// Counting.
    Running,
    /// Counters frozen.
    Capturing,
    /// Power may be removed.
    Suspended,
    /// Quiesce before reuse.
    Failed,
    /// Counters disabled.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Capturing => Handoff,
        Suspended => Stopped,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Channel layout and reset policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<const G: usize> {
    /// Number of adjacent banks per group.
    pub groups: [usize; G],
    /// Keep physical counts across reads and subtract the prior values.
    pub continuous: bool,
}

/// Synchronous owner of all banks in a sample domain.
pub struct Controller<M, const N: usize, const G: usize> {
    banks: [M; N],
    cfg: Config<G>,
    state: State,
    since: Instant,
    previous: [Counts; N],
}
impl<M: Mmio, const N: usize, const G: usize> Controller<M, N, G> {
    /// Bind apertures in hardware channel order. No register access.
    pub const fn new(banks: [M; N], cfg: Config<G>) -> Self {
        Self {
            banks,
            cfg,
            state: State::Attached,
            since: Instant::from_nanos(0),
            previous: [Counts {
                ccnt: 0,
                pmcnt0: 0,
                pmcnt1: 0,
            }; N],
        }
    }
    /// Lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Immutable layout.
    #[must_use]
    pub const fn config(&self) -> Config<G> {
        self.cfg
    }
    fn control(&self, value: u32) {
        for m in &self.banks {
            m.write(PMNC, value);
        }
    }
    fn check(&self, enabled: bool) -> Result<()> {
        for (i, m) in self.banks.iter().enumerate() {
            let v = m.read(PMNC);
            if v == u32::MAX {
                return Err(Error::Gone);
            }
            if (v & BIT_GLBCNTEN != 0) != enabled {
                return Err(Fault::Enable(i).into());
            }
        }
        Ok(())
    }
    fn failed(&mut self, h: &(impl Diag + ?Sized), e: Error) -> Error {
        self.control(BIT_RESETALL);
        enter(h, &mut self.state, State::Failed);
        e
    }
    fn reset(&mut self, h: &(impl Clock + Diag + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        // linux: exynos_devfreq_um_init, exynos_init_ppc.
        for m in &self.banks {
            m.write(PMNC, BIT_REGVALUE | BIT_RESETALL);
            m.write(CNTENS, BIT_CHVALUE);
        }
        self.check(false).map_err(|e| self.failed(h, e))?;
        self.control(BIT_REGVALUE | BIT_GLBCNTEN);
        self.check(true).map_err(|e| self.failed(h, e))?;
        self.previous.fill(Counts::default());
        self.since = h.now();
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Initialize all channels before starting the first one.
    pub fn start(&mut self, h: &(impl Clock + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        if !covers(&self.cfg.groups, N) {
            return Err(Invalid::Layout.into());
        }
        self.reset(h)
    }
    /// Stop every bank before reading any payload. Payloads allow all ones.
    /// In continuous mode keep raw values and extend interval counts
    /// across a wrap. linux: exynos_devfreq_get_dev_status.
    #[inline]
    pub fn sample(&mut self, h: &(impl Clock + Diag + ?Sized)) -> Result<Sample<N, G>> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let end = h.now();
        if end <= self.since {
            return Err(Invalid::Time.into());
        }
        let elapsed_ns = end.as_nanos() - self.since.as_nanos();
        enter(h, &mut self.state, State::Capturing);
        self.control(BIT_REGVALUE);
        self.check(false).map_err(|e| self.failed(h, e))?;
        let raw: [Counts; N] = core::array::from_fn(|i| {
            let m = &self.banks[i];
            Counts {
                ccnt: m.read(CCNT),
                pmcnt0: m.read(PMCNT0),
                pmcnt1: m.read(PMCNT1),
            }
        });
        let delta: [Counts; N] = core::array::from_fn(|i| raw[i].since(self.previous[i]));
        let groups = select(self.cfg.groups, &delta).map_err(|e| self.failed(h, e))?;
        if !self.cfg.continuous {
            self.control(BIT_REGVALUE | BIT_RESETALL);
        }
        self.control(BIT_REGVALUE | BIT_GLBCNTEN);
        self.check(true).map_err(|e| self.failed(h, e))?;
        if self.cfg.continuous {
            self.previous = raw;
        }
        self.since = end;
        enter(h, &mut self.state, State::Running);
        Ok(Sample {
            end,
            elapsed_ns,
            raw,
            groups,
        })
    }
    fn quiesce(&mut self, h: &(impl Diag + ?Sized), to: State) -> Result<()> {
        // linux: exynos_devfreq_um_exit. Clear enables explicitly as well.
        self.control(BIT_RESETALL);
        for m in &self.banks {
            m.write(CNTENC, BIT_CHVALUE);
        }
        self.check(false).map_err(|e| self.failed(h, e))?;
        enter(h, &mut self.state, to);
        Ok(())
    }
    /// Discard the partial window before removing power.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.quiesce(h, State::Suspended)
    }
    /// Rebind counters and reset the time baseline after power returns.
    pub fn resume(&mut self, h: &(impl Clock + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.reset(h)
    }
    /// Stop after the final sample or recover from an interrupted capture.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if matches!(
            self.state,
            State::Stopped | State::Suspended | State::Attached
        ) {
            enter(h, &mut self.state, State::Stopped);
            return Ok(());
        }
        self.quiesce(h, State::Stopped)
    }
}
