//! Per-core service access. Linux drivers/soc/qcom/core_hang_detect.c
//! msm_hang_detect_probe, store_threshold, store_pmu_event_sel, store_enable.
use crate::{Change, Fault, Invalid, Registers, Result, Settings, error::bus, regs::Control};
use hw::{Hal, lifecycle::enter};
use scm::{Scm, io};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources validated without register access.
    Attached,
    /// Reading initial settings.
    Starting,
    /// Settings synchronized.
    Running,
    /// A requested change may have reached some cores.
    Updating,
    /// Restoring firmware state.
    Stopping,
    /// Original monitor configuration restored.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Updating => Configured,
        Stopping => Configured,
        Stopped => Stopped,
    }
}

/// Physical monitor words keyed by logical CPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<const N: usize> {
    /// A missing pair skips this CPU.
    pub cpus: [Option<Registers>; N],
}

impl<const N: usize> Config<N> {
    /// Reject empty maps and aliased words before contacting firmware.
    pub fn validate(&self) -> Result<()> {
        let mut found = false;
        for (i, pair) in self.cpus.iter().enumerate() {
            if let Some(r) = pair {
                if !r.valid() || self.cpus[..i].iter().flatten().any(|p| p.overlaps(*r)) {
                    return Err(Invalid::Address.into());
                }
                found = true;
            }
        }
        if !found {
            return Err(Invalid::Cpu.into());
        }
        Ok(())
    }
}

async fn read(
    s: &mut (impl Scm + ?Sized),
    h: &(impl Hal + ?Sized),
    r: Registers,
) -> Result<(Control, Settings)> {
    let ctrl = Control(io::read32(s, h, r.config).await.map_err(bus)?);
    let threshold = io::read32(s, h, r.threshold).await.map_err(bus)?;
    Ok((ctrl, Settings::decode(ctrl, threshold)))
}

// Confirm that a disabled detector is no longer armed before changing its
// threshold. Preserve the other fields of the most recent read on rearm.
async fn program(
    s: &mut (impl Scm + ?Sized),
    h: &(impl Hal + ?Sized),
    cpu: usize,
    r: Registers,
    want: Settings,
) -> Result<()> {
    let (mut ctrl, now) = read(s, h, r).await?;
    if now == want {
        return Ok(());
    }
    if now.enabled {
        let off = ctrl.without(Control::ENABLE);
        io::write32(s, h, r.config, off.0).await.map_err(bus)?;
        ctrl = Control(io::read32(s, h, r.config).await.map_err(bus)?);
        if ctrl.is_set(Control::ENABLE) {
            return Err(Fault::Readback(cpu).into());
        }
    }
    if now.threshold != want.threshold {
        io::write32(s, h, r.threshold, want.threshold)
            .await
            .map_err(bus)?;
        if io::read32(s, h, r.threshold).await.map_err(bus)? != want.threshold {
            return Err(Fault::Readback(cpu).into());
        }
    }
    let word = want.encode(ctrl)?;
    if word != ctrl {
        io::write32(s, h, r.config, word.0).await.map_err(bus)?;
        let got = Control(io::read32(s, h, r.config).await.map_err(bus)?);
        if Settings::decode(got, want.threshold) != want {
            return Err(Fault::Readback(cpu).into());
        }
    }
    Ok(())
}

/// Exclusive owner of the per-CPU hang monitor controls.
pub struct Controller<const N: usize> {
    cfg: Config<N>,
    state: State,
    original: [Settings; N],
    desired: [Settings; N],
}
impl<const N: usize> Controller<N> {
    /// Bind caller-supplied register pairs without I/O.
    pub fn new(cfg: Config<N>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::Attached,
            original: [Settings::default(); N],
            desired: [Settings::default(); N],
        })
    }
    /// Monitor resources.
    pub const fn config(&self) -> &Config<N> {
        &self.cfg
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Obtain the settings that recovery will establish.
    pub fn target(&self, cpu: usize) -> Option<Settings> {
        matches!(
            self.state,
            State::Running | State::Updating | State::Stopping
        )
        .then(|| {
            self.cfg
                .cpus
                .get(cpu)
                .copied()
                .flatten()
                .map(|_| self.desired[cpu])
        })
        .flatten()
    }
    /// Observe and save inherited settings. No register writes.
    pub async fn start(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Starting | State::Stopped
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        for (i, pair) in self.cfg.cpus.iter().enumerate() {
            if let Some(r) = pair {
                self.original[i] = read(s, h, *r).await?.1;
            }
        }
        self.desired = self.original;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Observe one core, including during a partial transition.
    pub async fn sample(
        &self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        cpu: usize,
    ) -> Result<Settings> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let r = self
            .cfg
            .cpus
            .get(cpu)
            .copied()
            .flatten()
            .ok_or(Invalid::Cpu)?;
        Ok(read(s, h, r).await?.1)
    }
    /// Change all participating monitors. Validate every requested field
    /// before making any changes. On cancellation or access failure call
    /// [Self::recover] or [Self::stop].
    pub async fn apply(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        change: Change,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let mut desired = self.desired;
        for (v, pair) in desired.iter_mut().zip(&self.cfg.cpus) {
            if pair.is_some() {
                *v = v.changed(change)?;
            }
        }
        self.desired = desired;
        self.recover(s, h).await
    }
    async fn sync(&self, s: &mut (impl Scm + ?Sized), h: &(impl Hal + ?Sized)) -> Result<()> {
        for (cpu, pair) in self.cfg.cpus.iter().enumerate() {
            if let Some(r) = pair {
                program(s, h, cpu, *r, self.desired[cpu]).await?;
            }
        }
        Ok(())
    }
    /// Reconcile after a partially applied update or loss of register state.
    /// Reread every pair so a lost acknowledgement needs no blind replay.
    pub async fn recover(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Updating | State::Running) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Updating);
        self.sync(s, h).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Restore each CPU's own inherited settings. Repeat after an interrupted
    /// stop. An interrupted handoff has made no changes.
    pub async fn stop(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => return Err(Invalid::State.into()),
            State::Starting => {}
            State::Updating | State::Running | State::Stopping => {
                self.desired = self.original;
                enter(h, &mut self.state, State::Stopping);
                self.sync(s, h).await?;
            }
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
