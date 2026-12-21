//! Hardware divider programming. linux: google_bcl_core.c, google_bcl_util.c.
//! The clock register space can disappear during idle. Test the PMU
//! first and defer programming until the power-on notification.
use crate::{
    Error, Fault, Invalid, Result,
    error::system,
    regs::{
        AUR_STATE, BIG_DISPATCH, BIG_STATE, CLKOUT, CPU_STATUS, FILTER, GRAPHICS_STATE,
        GRAPHICS_STATUS, HEAVY, LIGHT, LITTLE_STATUS, MID_DISPATCH, MID_STATE, STEP, TPU_STATE,
        TPU_STATUS,
    },
};
use hw::{Diag, Mmio, Reg, lifecycle::enter};
use syscon::Syscon;
/// One physical limiter instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    /// Little CPU cluster.
    Little,
    /// Middle CPU cluster.
    Middle,
    /// Big CPU cluster.
    Big,
    /// Tensor accelerator domain.
    Tpu,
    /// Graphics domain.
    Graphics,
    /// Aurora domain.
    Aurora,
}

/// Non-boot CPU cluster.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cluster {
    /// Middle cluster.
    Middle,
    /// Big cluster.
    Big,
}

impl Cluster {
    const fn dispatch(self) -> Reg<u32> {
        match self {
            Self::Middle => MID_DISPATCH,
            Self::Big => BIG_DISPATCH,
        }
    }
    /// Read the dispatch blocker through SYSREG_CPUCL0.
    pub fn read(self, s: &(impl Syscon + ?Sized)) -> Result<u32> {
        s.read(self.dispatch()).map_err(system)
    }
    /// Replace only the owned dispatch fields and verify the result.
    /// A full-width dispatch word can legitimately contain all ones.
    pub fn update(self, s: &mut (impl Syscon + ?Sized), mask: u32, bits: u32) -> Result<()> {
        s.update(self.dispatch(), mask, bits).map_err(system)?;
        if mask != 0 && self.read(s)? & mask != bits & mask {
            return Err(Fault::Latch(self.dispatch().offset).into());
        }
        Ok(())
    }
}
impl Domain {
    /// Active power condition. No clock-bank access occurs here.
    pub fn powered(self, pmu: &(impl Syscon + ?Sized)) -> Result<bool> {
        let (r, mask, expected) = match self {
            Self::Little => return Ok(true),
            Self::Middle => (MID_STATE, 0x10, 0x10),
            Self::Big => (BIG_STATE, 0x10, 0x10),
            Self::Tpu => (TPU_STATE, 0x80, 0),
            Self::Graphics => (GRAPHICS_STATE, 0x80, 0),
            Self::Aurora => (AUR_STATE, 0x80, 0),
        };
        Ok(pmu.status(r).map_err(system)? & mask == expected)
    }
    /// Live divider status. On Aurora this replaces the filter.
    pub const fn status(self) -> Reg<u32> {
        match self {
            Self::Little => LITTLE_STATUS,
            Self::Middle | Self::Big => CPU_STATUS,
            Self::Tpu => TPU_STATUS,
            Self::Graphics => GRAPHICS_STATUS,
            Self::Aurora => FILTER,
        }
    }
}
/// Hardware-specific ratio fields. An absent field stays with firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ratios {
    /// Keep firmware ratios.
    Keep,
    /// The little cluster aliases its single ratio at VDROOP_FLT.
    Single(u32),
    /// The remaining banks except Aurora have separate ratios and filter.
    Dual {
        /// Heavy load.
        heavy: u32,
        /// Light load.
        light: u32,
        /// Optional VDROOP_FLT.
        filter: Option<u32>,
    },
}
/// Caller-selected divider settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    /// CLKDIVSTEP word.
    pub step: u32,
    /// Divider ratios and droop filtering.
    pub ratios: Ratios,
    /// Optional clock output selection.
    pub output: Option<u32>,
}

impl Profile {
    /// Reject a write to a register with a different purpose in this bank.
    pub const fn valid(self, domain: Domain) -> bool {
        match self.ratios {
            Ratios::Keep => true,
            Ratios::Single(_) => matches!(domain, Domain::Little),
            Ratios::Dual { .. } => !matches!(domain, Domain::Little | Domain::Aurora),
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No changes made.
    Attached,
    /// Capturing or updating the divider.
    Programming,
    /// Configured and powered.
    Running,
    /// Waiting for the next powered interval.
    Suspended,
    /// Restoring original register values.
    Restoring,
    /// Original configuration restored.
    Stopped,
    /// Programming requires a retry.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Programming => Handoff,
        Running => Running,
        Suspended => Configured,
        Restoring => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}

const REGS: [Reg<u32>; 5] = [HEAVY, LIGHT, FILTER, STEP, CLKOUT];
type Words = [Option<u32>; 5];
fn words(profile: Profile) -> Words {
    let (heavy, light, filter) = match profile.ratios {
        Ratios::Keep => (None, None, None),
        Ratios::Single(v) => (None, None, Some(v)),
        Ratios::Dual {
            heavy,
            light,
            filter,
        } => (Some(heavy), Some(light), filter),
    };
    [heavy, light, filter, Some(profile.step), profile.output]
}
/// Exclusive owner of the selected divider bank.
pub struct Controller<M> {
    m: M,
    domain: Domain,
    profile: Profile,
    saved: Words,
    stopping: bool,
    state: State,
}
impl<M: Mmio> Controller<M> {
    /// Validate the profile without touching a power-gated bank.
    pub fn new(m: M, domain: Domain, profile: Profile) -> Result<Self> {
        if !profile.valid(domain) {
            return Err(Error::Invalid(Invalid::Profile));
        }
        Ok(Self {
            m,
            domain,
            profile,
            saved: [None; 5],
            stopping: false,
            state: State::Attached,
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Most recently requested settings, including a pending replay.
    pub const fn profile(&self) -> Profile {
        self.profile
    }
    /// Return ownership of the mapping.
    pub fn into_inner(self) -> M {
        self.m
    }
    fn read_status(&self) -> Result<u32> {
        match self.m.read(self.domain.status()) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    fn apply(&mut self) -> Result<()> {
        self.read_status()?;
        let desired = if self.stopping {
            [None; 5]
        } else {
            words(self.profile)
        };
        let mut saved = self.saved;
        for (i, r) in REGS.into_iter().enumerate() {
            if desired[i].is_some() && saved[i].is_none() {
                saved[i] = Some(self.m.read(r));
            }
        }
        // Full-width configuration may legitimately read all ones.
        self.read_status()?;
        self.saved = saved;
        for (i, r) in REGS.into_iter().enumerate() {
            if let Some(v) = desired[i].or(saved[i]) {
                self.m.write(r, v);
                if self.m.read(r) != v {
                    self.read_status()?;
                    return Err(Error::Device(Fault::Latch(r.offset)));
                }
            }
        }
        self.read_status()?;
        for (i, v) in desired.into_iter().enumerate() {
            if v.is_none() {
                self.saved[i] = None;
            }
        }
        Ok(())
    }
    fn update(&mut self, pmu: &(impl Syscon + ?Sized), h: &(impl Diag + ?Sized)) -> Result<bool> {
        enter(
            h,
            &mut self.state,
            if self.stopping {
                State::Restoring
            } else {
                State::Programming
            },
        );
        let result = (|| {
            if self.stopping && self.saved.iter().all(Option::is_none) {
                return Ok(true);
            }
            if !self.domain.powered(pmu)? {
                return Ok(false);
            }
            self.apply()?;
            Ok(true)
        })();
        let next = match result {
            Ok(true) if self.stopping => State::Stopped,
            Ok(true) => State::Running,
            Ok(false) if self.stopping => State::Restoring,
            Ok(false) => State::Suspended,
            Err(_) => State::Failed,
        };
        enter(h, &mut self.state, next);
        result
    }
    /// Take over the bank. False defers programming until [`Self::resume`].
    pub fn start(
        &mut self,
        pmu: &(impl Syscon + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.stopping = false;
        self.update(pmu, h)
    }
    /// Replace or queue a divider profile. Fields returned to firmware
    /// are restored from the original handoff snapshot.
    pub fn configure(
        &mut self,
        pmu: &(impl Syscon + ?Sized),
        h: &(impl Diag + ?Sized),
        profile: Profile,
    ) -> Result<bool> {
        if !profile.valid(self.domain) {
            return Err(Error::Invalid(Invalid::Profile));
        }
        if !matches!(self.state, State::Running | State::Suspended) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.profile = profile;
        if self.state == State::Suspended {
            return Ok(false);
        }
        self.update(pmu, h)
    }
    /// Remember the active profile when the cluster is going offline.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Running | State::Suspended) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Replay after a power transition or retry an incomplete restore.
    pub fn resume(
        &mut self,
        pmu: &(impl Syscon + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        if !matches!(
            self.state,
            State::Running | State::Suspended | State::Restoring | State::Failed
        ) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.update(pmu, h)
    }
    /// Return the live step status, or None while gated.
    pub fn status(
        &mut self,
        pmu: &(impl Syscon + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<Option<u32>> {
        if self.state == State::Suspended {
            return Ok(None);
        }
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let result = (|| {
            if !self.domain.powered(pmu)? {
                return Ok(None);
            }
            self.read_status().map(Some)
        })();
        match result {
            Ok(None) => enter(h, &mut self.state, State::Suspended),
            Err(_) => enter(h, &mut self.state, State::Failed),
            Ok(Some(_)) => (),
        }
        result
    }
    /// Restore the original settings. Keep the controller until this
    /// returns true or a delayed restore completes on resume.
    pub fn stop(&mut self, pmu: &(impl Syscon + ?Sized), h: &(impl Diag + ?Sized)) -> Result<bool> {
        self.stopping = true;
        self.update(pmu, h)
    }
}
