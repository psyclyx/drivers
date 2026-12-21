//! Runtime PMUCAL power sequences. linux: pmucal_local.c,
//! pmucal_local_enable and pmucal_local_disable.
use crate::{
    Banks, Domain, Error, Fault, Invalid, Result, Unit, Wait,
    error::access,
    layout,
    regs::{CONTROLLER_OPTION, PLL_CON, QCH_CON},
    retention::Image,
    wire,
};
use core::{num::NonZeroU32, time::Duration};
use hw::{Bound, Diag, Mmio, Reg, Sleep, lifecycle::enter, time::us, wait};
use smccc::Monitor;
use syscon::Syscon;
/// Runtime power deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Local power control acknowledgement.
    pub power: Bound,
    /// Restored PLL lock.
    pub lock: Bound,
    /// Embedded power island request setup time.
    pub embedded: Duration,
}
impl Timeouts {
    /// linux: pmucal_rae_wait, embedded_g3d_on.
    pub const LINUX: Self = Self {
        power: Bound::new(us(5000), us(1)),
        lock: Bound::new(us(5000), us(1)),
        embedded: us(280),
    };
}
/// An independent domain and its optional trusted context.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Local power island.
    pub domain: Domain,
    /// Firmware-provided need_smc identifier.
    pub secure_id: Option<NonZeroU32>,
    /// Wait bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// No trusted service required unless specified by the host.
    pub const fn new(domain: Domain) -> Self {
        Self {
            domain,
            secure_id: None,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Waiting for firmware handoff.
    Attached,
    /// Domain powered.
    On,
    /// Capturing registers.
    Saving,
    /// Saving the trusted context.
    SaveSecure,
    /// Requesting power down.
    Disable,
    /// Requesting and confirming power down.
    WaitOff,
    /// Power off.
    Off,
    /// Requesting power up.
    Enable,
    /// Requesting and confirming power up.
    WaitOn,
    /// Restoring trusted registers.
    RestoreSecure,
    /// Restoring clock and system control registers.
    Restoring,
}
hw::staged! {
    State {
        Attached => Attached,
        On => Running,
        Saving => Configured,
        SaveSecure => Configured,
        Disable => Configured,
        WaitOff => Configured,
        Off => Stopped,
        Enable => Handoff,
        WaitOn => Handoff,
        RestoreSecure => Handoff,
        Restoring => Configured,
    }
}
impl State {
    /// Direction of an unfinished operation.
    pub const fn pending(self) -> Option<bool> {
        match self {
            Self::Saving | Self::SaveSecure | Self::Disable | Self::WaitOff => Some(false),
            Self::Enable | Self::WaitOn | Self::RestoreSecure | Self::Restoring => Some(true),
            Self::Attached | Self::On | Self::Off => None,
        }
    }
}
/// One local power island. The context belongs to its caller.
pub struct Controller<'a> {
    state: State,
    cfg: Config,
    image: Image<'a>,
}
impl<'a> Controller<'a> {
    /// Bind the retention buffer. No register accesses.
    pub fn new(cfg: Config, storage: &'a mut [u32]) -> Result<Self> {
        Ok(Self {
            state: State::Attached,
            cfg,
            image: Image::new(storage, cfg.domain.words(), Some(cfg.domain))?,
        })
    }
    /// Current state, including a resumable transition.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Inspect this cycle's retained word while powered down.
    pub fn retained(&self, u: Unit, r: Reg<u32>) -> Option<u32> {
        self.image.get(layout::local(self.cfg.domain), u, r)
    }
    /// Sample the current power acknowledgement.
    pub fn powered(&self, p: &impl Syscon) -> Result<bool> {
        Ok(p.status(self.cfg.domain.status()).map_err(access)? & 1 != 0)
    }
    /// Validate windows and adopt firmware power state.
    pub fn start(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &impl Syscon,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Attached {
            return Err(Invalid::State.into());
        }
        b.check(self.cfg.domain)?;
        let state = if self.powered(p)? {
            State::On
        } else {
            State::Off
        };
        enter(h, &mut self.state, state);
        Ok(())
    }
    fn secure(&self, monitor: &mut impl Monitor, restore: bool) -> Result<()> {
        if let Some(id) = self.cfg.secure_id {
            let r = monitor
                .invoke(wire::tzpc(id.get(), restore))
                .map_err(access)?;
            let status = (r[0] as u32).cast_signed();
            if status != 0 {
                return Err(Error::Device(Fault::Firmware(status)));
            }
        }
        Ok(())
    }
    async fn wait<H: Sleep + Diag + ?Sized>(
        &self,
        p: &mut impl Syscon,
        h: &H,
        on: bool,
    ) -> Result<()> {
        // A monitor error may arrive after CONFIGURATION has latched.
        // Inspect the always-on bank before issuing or repeating a request.
        // The domain's CMU may already be inaccessible at this point.
        let cfg = self.cfg.domain.config();
        let old = p.status(cfg).map_err(access)?;
        let target = u32::from(on);
        if old & 1 != target {
            p.write(cfg, syscon::merge(old, 1, target))
                .map_err(access)?;
            if p.status(cfg).map_err(access)? & 1 != target {
                return Err(Fault::Readback(cfg.offset).into());
            }
        }
        let label = if on { Wait::On } else { Wait::Off };
        wait::until(h, label, self.cfg.timeouts.power, || {
            match self.powered(p) {
                Ok(value) => (value == on).then_some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Switch the domain or resume an interrupted operation. An error
    /// preserves the first unfinished stage. Retry with the same target
    /// and resources. A completed secure request is never replayed.
    pub async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &Banks<'_, impl Mmio>,
        p: &mut impl Syscon,
        fw: &mut impl Monitor,
        h: &H,
        on: bool,
    ) -> Result<()> {
        let id = self.cfg.domain;
        b.check(id)?;
        if self.state == State::Attached || self.state.pending().is_some_and(|target| target != on)
        {
            return Err(Invalid::State.into());
        }
        if self.state.pending().is_none() {
            if self.powered(p)? != (self.state == State::On) {
                return Err(Fault::Changed.into());
            }
            if on == (self.state == State::On) {
                return Ok(());
            }
            enter(
                h,
                &mut self.state,
                if on { State::Enable } else { State::Saving },
            );
        }
        loop {
            let next = match self.state {
                State::Attached => return Err(Invalid::State.into()),
                State::On | State::Off => return Ok(()),
                State::Saving => {
                    self.image.capture(layout::local(id), b, p)?;
                    State::SaveSecure
                }
                State::SaveSecure => {
                    self.secure(fw, false)?;
                    State::Disable
                }
                State::Disable => {
                    if id == Domain::EmbeddedG3d {
                        b.update(id.cmu(), QCH_CON.at(17, 4), 7, 6)?;
                    } else {
                        b.update(id.cmu(), CONTROLLER_OPTION, 1 << 24, 0)?;
                    }
                    if !self.powered(p)? {
                        return Err(Fault::Changed.into());
                    }
                    State::WaitOff
                }
                State::WaitOff => {
                    self.wait(p, h, false).await?;
                    if id == Domain::EmbeddedG3d {
                        embedded_off(b)?;
                        p.status(crate::regs::SYSTEM_CTRL).map_err(access)?;
                    }
                    State::Off
                }
                State::Enable => {
                    if id == Domain::EmbeddedG3d {
                        embedded_on(b, p)?;
                        p.status(crate::regs::SYSTEM_CTRL).map_err(access)?;
                        wait::delay(h, self.cfg.timeouts.embedded).await;
                    }
                    State::WaitOn
                }
                State::WaitOn => {
                    self.wait(p, h, true).await?;
                    State::RestoreSecure
                }
                State::RestoreSecure => {
                    self.secure(fw, true)?;
                    State::Restoring
                }
                State::Restoring => {
                    self.image
                        .restore(layout::local(id), b, p, h, self.cfg.timeouts.lock)
                        .await?;
                    if !self.powered(p)? {
                        return Err(Fault::Changed.into());
                    }
                    self.image.discard();
                    State::On
                }
            };
            enter(h, &mut self.state, next);
        }
    }
}
fn embedded_on(b: &Banks<'_, impl Mmio>, p: &mut impl Syscon) -> Result<()> {
    let u = Unit::CmuG3d;
    for i in 0..2 {
        b.update(u, PLL_CON.at(i, 128).at(1, 4), u32::MAX, 0x3800_0003)?;
        b.update(u, PLL_CON.at(i, 128), 16, 16)?;
    }
    for i in 0..4 {
        b.update(u, Reg::new(0x630).at(i, 16), 16, 16)?;
    }
    p.update(crate::regs::EMBEDDED_G3D_OUT, 4, 4)
        .map_err(access)
}
fn embedded_off(b: &Banks<'_, impl Mmio>) -> Result<()> {
    let u = Unit::CmuG3d;
    b.update(u, QCH_CON.at(17, 4), 7, 2)?;
    for i in 0..4 {
        b.update(u, Reg::new(0x630).at(i, 16), 16, 0)?;
    }
    for i in 0..2 {
        b.update(u, PLL_CON.at(i, 128), 16, 0)?;
        b.update(u, PLL_CON.at(i, 128).at(1, 4), u32::MAX, 0x1800_0001)?;
    }
    Ok(())
}
