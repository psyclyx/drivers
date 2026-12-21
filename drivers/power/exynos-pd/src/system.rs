//! Global initialization and the AP side of system sleep. The
//! platform sets wake masks, votes for the oscillator, enters sleep
//! through its idle backend, and samples the ACPM wake counters.
use crate::{
    Banks, Domain, Invalid, Result, Timeouts, Unit, Unsupported,
    error::access,
    layout,
    mapping::{latch, pmu_write},
    regs::{
        EXT_REGULATOR_DURATION, INTR_BID_CLEAR, INTR_BID_PEND, SYSTEM_CTRL, TOP_OUT, WAKEUP_INT_EN,
    },
    retention::{self, Image, Section},
    sequences::{ACK, CANCEL, EARLY, ENTER, EWF, EXIT, INIT, RESTORE, TOP},
    wire::Hint,
};
use hw::{Diag, Mmio, Reg, Sleep, lifecycle::enter};
use syscon::Syscon;

#[derive(Clone, Copy)]
pub(crate) enum Op {
    Write(Unit, usize, u32, u32),
    Gating(Unit, usize, Domain),
    Pmu(usize, u32, u32),
    Disarm(usize),
    Clear(usize, u32),
    Set(u8),
}
impl Op {
    const fn unit(self) -> Option<Unit> {
        match self {
            Self::Write(u, ..) | Self::Gating(u, ..) => Some(u),
            Self::Clear(..) => Some(Unit::Interrupt),
            Self::Pmu(..) | Self::Set(_) | Self::Disarm(_) => None,
        }
    }
    fn apply(
        self,
        banks: &Banks<'_, impl Mmio>,
        pmu: &mut impl Syscon,
        conditional: bool,
        sampled: &mut Option<u32>,
    ) -> Result<()> {
        match self {
            Self::Write(u, r, m, v) => banks.update(u, Reg::new(r), m, v),
            Self::Gating(u, r, d) => {
                if !conditional || pmu.status(d.status()).map_err(access)? & 1 != 0 {
                    banks.update(u, Reg::new(r), u32::MAX, u32::MAX)?;
                }
                Ok(())
            }
            Self::Pmu(r, m, v) => pmu_write(pmu, Reg::new(r), m, v),
            Self::Disarm(i) => latch(pmu, WAKEUP_INT_EN.at(i, 32), 0),
            Self::Clear(group, mask) => {
                let m = banks.get(Unit::Interrupt)?;
                // linux: pmucal_clr_pend, only acknowledge observed bits.
                // Keep the exact W1C mask until the write completes. A
                // retry must not acknowledge newly asserted sources.
                let bits = if let Some(bits) = *sampled {
                    bits
                } else {
                    let pending = m.read(INTR_BID_PEND.at(group, 256));
                    if pending == u32::MAX {
                        pmu.status(SYSTEM_CTRL).map_err(access)?;
                    }
                    let bits = pending & mask;
                    *sampled = Some(bits);
                    bits
                };
                m.write(INTR_BID_CLEAR.at(group, 256), bits);
                Ok(())
            }
            Self::Set(bit) => pmu.update(TOP_OUT, 1 << bit, 1 << bit).map_err(access),
        }
    }
}
/// EXT_REGULATOR_DURATION and TCXO_DURATION, in raw PMU counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timings {
    /// MIF, TOP, CPUCL2, CPUCL1, G3D and TPU.
    pub regulators: [u32; 6],
    /// TCXO startup, low twenty bits.
    pub tcxo: u32,
}
impl Timings {
    /// Initial counts from the SoC calibration table.
    pub const LINUX: Self = Self {
        regulators: [580, 160, 160, 160, 190, 160],
        tcxo: 1644,
    };
}
/// Banks needed for the optional one-time calibration sequence.
pub fn init_uses(unit: Unit) -> bool {
    INIT.iter().chain(EWF).any(|op| op.unit() == Some(unit))
}
/// Apply reset-time clock, memory, regulator and early-wakeup defaults.
/// Only call during initialization with all the target banks accessible.
/// Firmware may have already performed these steps.
pub fn initialize(b: &Banks<'_, impl Mmio>, p: &mut impl Syscon, t: Timings) -> Result<()> {
    if t.tcxo > 0x000f_ffff {
        return Err(Invalid::Timing.into());
    }
    for op in INIT.iter().chain(EWF) {
        if let Some(u) = op.unit() {
            b.get(u)?;
        }
    }
    for op in INIT {
        op.apply(b, p, false, &mut None)?;
    }
    for (i, duration) in t.regulators.into_iter().enumerate() {
        p.write(EXT_REGULATOR_DURATION.at(i, 4), duration)
            .map_err(access)?;
    }
    pmu_write(p, EXT_REGULATOR_DURATION.at(6, 4), 0x000f_ffff, t.tcxo)?;
    for op in EWF {
        op.apply(b, p, false, &mut None)?;
    }
    Ok(())
}
/// AP-side sequences provided by flexpmu_cal_system_zuma.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// System idle.
    Sicd = 0,
    /// Stop.
    Stop = 3,
    /// Suspend with cluster-dependent state.
    Sleep = 8,
    /// Suspend retaining SLC monitoring.
    SlcMonitor = 14,
}
impl Mode {
    /// Check a SYS_* power-down code. This namespace differs from CPU_INFORM.
    pub fn from_id(id: u8) -> Result<Self> {
        match id {
            0 => Ok(Self::Sicd),
            3 => Ok(Self::Stop),
            8 => Ok(Self::Sleep),
            14 => Ok(Self::SlcMonitor),
            _ => Err(Unsupported::Mode.into()),
        }
    }
    /// CPU_INFORM hint for the entering core.
    pub const fn hint(self) -> Hint {
        match self {
            Self::Sicd => Hint::Sicd,
            Self::Stop => Hint::Stop,
            Self::Sleep => Hint::Sleep,
            Self::SlcMonitor => Hint::SlcMonitor,
        }
    }
    const fn layout(self) -> &'static [Section] {
        match self {
            Self::Sleep => layout::SLEEP,
            Self::SlcMonitor => layout::SLCMON,
            Self::Sicd | Self::Stop => &[],
        }
    }
    /// Retained context capacity in words.
    pub const fn words(self) -> usize {
        retention::words(self.layout())
    }
    /// Whether the full (normal and early return) path references a bank.
    pub fn uses(self, u: Unit) -> bool {
        self.layout().iter().any(|s| s.unit == u)
            || u == Unit::Interrupt
            || self != Self::Sicd && RESTORE.iter().any(|op| op.unit() == Some(u))
    }
    fn resume(self, early: bool) -> [&'static [Op]; 4] {
        if early {
            return [
                ACK,
                if self == Self::Sicd { &[] } else { EARLY },
                CANCEL,
                &[],
            ];
        }
        if self == Self::Sicd {
            return [ACK, &[], &[], &[]];
        }
        [
            ACK,
            EXIT,
            RESTORE,
            if self == Self::Stop { &[] } else { TOP },
        ]
    }
}
/// Early wakeup detection based on the ACPM AP power-down counter.
/// An unchanged count means firmware never collapsed the AP.
pub const fn early_wakeup(before: u32, after: u32) -> bool {
    before == after
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum SleepState {
    /// Ready for system suspend.
    Running,
    /// Arming the wake path.
    Preparing,
    /// Ready to enter sleep.
    Suspended,
    /// Exit or early-wakeup sequence.
    Waking,
    /// Restoring context.
    Restoring,
}
hw::staged! {
    SleepState {
        Running => Running,
        Preparing => Configured,
        Suspended => Stopped,
        Waking => Handoff,
        Restoring => Configured,
    }
}
/// AP-side system sleep state, independent of runtime-domain controllers.
pub struct System<'a> {
    state: SleepState,
    mode: Mode,
    image: Image<'a>,
    cursor: usize,
    sampled: Option<u32>,
    early: bool,
    timeouts: Timeouts,
}
impl<'a> System<'a> {
    /// Bind storage for one sleep mode.
    pub fn new(mode: Mode, storage: &'a mut [u32], timeouts: Timeouts) -> Result<Self> {
        Ok(Self {
            state: SleepState::Running,
            mode,
            image: Image::new(storage, mode.words(), None)?,
            cursor: 0,
            sampled: None,
            early: false,
            timeouts,
        })
    }
    /// Current system transition.
    pub const fn state(&self) -> SleepState {
        self.state
    }
    /// Selected calibration table.
    pub const fn mode(&self) -> Mode {
        self.mode
    }
    /// Inspect a retained value, if the region was powered during the save.
    pub fn retained(&self, u: Unit, r: Reg<u32>) -> Option<u32> {
        self.image.get(self.mode.layout(), u, r)
    }
    pub(crate) fn validate(&self, b: &Banks<'_, impl Mmio>) -> Result<()> {
        for &unit in Unit::ALL {
            if self.mode.uses(unit) {
                b.get(unit)?;
            }
        }
        Ok(())
    }
    /// Save the clock context and arm entry. Resume an interrupted
    /// monitor sequence at the first operation still outstanding.
    pub fn prepare(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        self.validate(b)?;
        match self.state {
            SleepState::Running => {
                p.status(SYSTEM_CTRL).map_err(access)?;
                self.image.capture(self.mode.layout(), b, p)?;
                self.cursor = 0;
                self.sampled = None;
                enter(h, &mut self.state, SleepState::Preparing);
            }
            SleepState::Preparing => {}
            _ => return Err(Invalid::State.into()),
        }
        if self.mode != Mode::Sicd {
            while let Some(op) = ENTER.get(self.cursor) {
                self.step(*op, b, p, false)?;
            }
        }
        enter(h, &mut self.state, SleepState::Suspended);
        Ok(())
    }
    fn step(
        &mut self,
        op: Op,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        conditional: bool,
    ) -> Result<()> {
        op.apply(b, p, conditional, &mut self.sampled)?;
        if !matches!(op, Op::Disarm(_)) {
            p.status(SYSTEM_CTRL).map_err(access)?;
        }
        self.sampled = None;
        self.cursor += 1;
        Ok(())
    }
    fn begin_resume<H: Diag + ?Sized>(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        h: &H,
        early: bool,
    ) -> Result<()> {
        self.validate(b)?;
        match self.state {
            SleepState::Suspended | SleepState::Preparing
                if early || self.state == SleepState::Suspended =>
            {
                self.early = early;
                self.cursor = 0;
                self.sampled = None;
                enter(h, &mut self.state, SleepState::Waking);
            }
            SleepState::Waking | SleepState::Restoring if self.early == early => {}
            _ => return Err(Invalid::State.into()),
        }
        if self.state == SleepState::Waking {
            let steps = self.mode.resume(early);
            for op in steps.into_iter().flatten().skip(self.cursor) {
                self.step(*op, b, p, self.mode == Mode::Sleep)?;
            }
            enter(h, &mut self.state, SleepState::Restoring);
        }
        Ok(())
    }
    /// Complete a normal wake or unwind after an early wake. Calls
    /// interrupted by a failed operation can be retried with the same outcome.
    pub async fn resume<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        h: &H,
        early: bool,
    ) -> Result<()> {
        self.begin_resume(b, p, h, early)?;
        self.image
            .restore(self.mode.layout(), b, p, h, self.timeouts.lock)
            .await?;
        self.finish_resume(p, h)
    }
    // SICD never retains clocks. The idle exit path can run synchronously.
    pub(crate) fn resume_idle(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        h: &(impl Diag + ?Sized),
        early: bool,
    ) -> Result<()> {
        if self.mode != Mode::Sicd {
            return Err(Invalid::State.into());
        }
        self.begin_resume(b, p, h, early)?;
        self.finish_resume(p, h)
    }
    fn finish_resume(&mut self, p: &impl Syscon, h: &(impl Diag + ?Sized)) -> Result<()> {
        p.status(SYSTEM_CTRL).map_err(access)?;
        self.image.discard();
        enter(h, &mut self.state, SleepState::Running);
        Ok(())
    }
}
