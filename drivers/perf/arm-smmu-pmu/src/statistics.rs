//! Statistics of the translation control unit. One switch behind the secure
//! monitor serves all of them, so they start and stop together.
use crate::{
    Error, Invalid, Result, Stat,
    error::monitor,
    regs::{STAT, STAT_BANKS, STAT_CONTROL, STATISTICS_WINDOW},
};
use hw::{Hal, Mmio, lifecycle::enter};
use scm::{Scm, io::write32};

/// Whether the statistics run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Off.
    Off,
    /// A start or stop did not finish. [`Statistics::stop`] ends this.
    Unsure,
    /// Counting.
    Running,
}
hw::staged! {
    Phase {
        Off => Attached,
        Unsure => Handoff,
        Running => Running,
    }
}
const N: usize = Stat::ALL.len();

/// The statistics of one SMMU.
pub struct Statistics<M> {
    m: M,
    base: u64,
    phase: Phase,
    previous: [u32; N],
    totals: [u64; N],
}
impl<M: Mmio> Statistics<M> {
    /// Bind the second window of `bytes`. `base` is the physical address
    /// of the first one, for the secure monitor. No I/O.
    pub fn new(m: M, bytes: usize, base: u64) -> Result<Self> {
        if bytes < STATISTICS_WINDOW || base.checked_add(STAT_BANKS).is_none() {
            return Err(Invalid::Window.into());
        }
        Ok(Self {
            m,
            base,
            phase: Phase::Off,
            previous: [0; N],
            totals: [0; N],
        })
    }
    /// Current phase.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Start all statistics from zero. The values written are those of
    /// Linux, which does not explain them. linux: smmu_pmu_event_start.
    pub async fn start<S: Scm + ?Sized>(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut S,
    ) -> Result<()> {
        if self.phase != Phase::Off {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.phase, Phase::Unsure);
        write(self.base, h, s, STAT_CONTROL, 1).await?;
        write(self.base, h, s, STAT_CONTROL, 0).await?;
        write(self.base, h, s, STAT_BANKS, 0).await?;
        self.previous = self.snapshot()?;
        self.totals = [0; N];
        enter(h, &mut self.phase, Phase::Running);
        Ok(())
    }
    /// Read all statistics. Call this before any of them can wrap at 32
    /// bits. linux: smmu_pmu_event_update.
    pub fn sample(&mut self) -> Result<()> {
        if self.phase != Phase::Running {
            return Err(Invalid::State.into());
        }
        let now = self.snapshot()?;
        for (i, total) in self.totals.iter_mut().enumerate() {
            let delta = now[i].wrapping_sub(self.previous[i]);
            *total = total.wrapping_add(u64::from(delta));
        }
        self.previous = now;
        Ok(())
    }
    /// Total up to the last sample.
    pub fn total(&self, stat: Stat) -> u64 {
        Stat::ALL
            .iter()
            .position(|s| *s == stat)
            .map_or(0, |i| self.totals[i])
    }
    /// Stop all statistics. Sample first for the last totals.
    /// linux: smmu_pmu_event_stop.
    pub async fn stop<S: Scm + ?Sized>(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut S,
    ) -> Result<()> {
        if self.phase == Phase::Off {
            return Ok(());
        }
        enter(h, &mut self.phase, Phase::Unsure);
        write(self.base, h, s, STAT_CONTROL, 2).await?;
        write(self.base, h, s, STAT_BANKS, 0x3_0000).await?;
        enter(h, &mut self.phase, Phase::Off);
        Ok(())
    }
    fn read(&self) -> [u32; N] {
        Stat::ALL.map(|s| self.m.read(STAT.at(s.index(), 4)))
    }
    fn snapshot(&self) -> Result<[u32; N]> {
        let now = self.read();
        // One of them may stand at all ones, but hardly all twenty.
        if now.contains(&u32::MAX) && self.read() == [u32::MAX; N] {
            return Err(Error::Gone);
        }
        Ok(now)
    }
}
async fn write<S: Scm + ?Sized>(
    base: u64,
    h: &(impl Hal + ?Sized),
    s: &mut S,
    offset: u64,
    value: u32,
) -> Result<()> {
    write32(s, h, base + offset, value).await.map_err(monitor)
}
