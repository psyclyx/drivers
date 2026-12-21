//! Power sequencing for split and single-register reference generators.
use crate::{
    Error, Fault, Invalid, Result,
    regs::{
        REFGEN_BG_CTRL_DISABLE, REFGEN_BG_CTRL_ENABLE, REFGEN_BG_CTRL_MASK, REFGEN_BIAS_EN_DISABLE,
        REFGEN_BIAS_EN_ENABLE, REFGEN_BIAS_EN_MASK, REFGEN_PWRDWN_CTRL5_MASK, REFGEN_REG_BG_CTRL,
        REFGEN_REG_BIAS_EN, REFGEN_REG_PWRDWN_CTRL5,
    },
};
use hw::{Diag, Mmio, Reg, Sleep, lifecycle::enter};
/// Register layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Config {
    /// Separate bandgap and bias controls, including SDM845.
    Split,
    /// Single power control field.
    Kona,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No I/O performed.
    New,
    /// Reference inactive.
    Disabled,
    /// Reference enabled.
    Enabled,
    /// Register state uncertain.
    Failed,
    /// Original firmware settings restored.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Disabled => Configured,
        Enabled => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Only the bits owned by the regulator. Preserve PHY bypass and trim.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    layout: Config,
    control: u32,
    bias: u32,
}
impl Snapshot {
    /// Extract the control and bias fields from hardware.
    pub const fn decode(layout: Config, control: u32, bias: u32) -> Self {
        match layout {
            Config::Split => Self {
                layout,
                control: control & REFGEN_BG_CTRL_MASK,
                bias: bias & REFGEN_BIAS_EN_MASK,
            },
            Config::Kona => Self {
                layout,
                control: control & REFGEN_PWRDWN_CTRL5_MASK,
                bias: 0,
            },
        }
    }
    /// linux: refgen_is_enabled, refgen_kona_is_enabled.
    pub const fn enabled(self) -> bool {
        match self.layout {
            Config::Split => {
                self.control == REFGEN_BG_CTRL_ENABLE && self.bias == REFGEN_BIAS_EN_ENABLE
            }
            Config::Kona => self.control != 0,
        }
    }
    /// Required fields for a resolved enable request.
    pub const fn request(layout: Config, on: bool) -> Self {
        match layout {
            Config::Split => Self {
                layout,
                control: if on {
                    REFGEN_BG_CTRL_ENABLE
                } else {
                    REFGEN_BG_CTRL_DISABLE
                },
                bias: if on {
                    REFGEN_BIAS_EN_ENABLE
                } else {
                    REFGEN_BIAS_EN_DISABLE
                },
            },
            Config::Kona => Self {
                layout,
                control: on as u32,
                bias: 0,
            },
        }
    }
}
/// One reference supply.
pub struct Controller<M> {
    mmio: M,
    cfg: Config,
    boot: Option<Snapshot>,
    state: State,
}
impl<M> Controller<M> {
    /// Attach without register accesses.
    pub const fn new(mmio: M, cfg: Config) -> Self {
        Self {
            mmio,
            cfg,
            boot: None,
            state: State::New,
        }
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Return the original mapping.
    pub fn into_inner(self) -> M {
        self.mmio
    }
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio> Controller<M> {
    /// Read all enable fields for this layout.
    pub fn status(&self) -> Result<Snapshot> {
        let (control, bias) = match self.cfg {
            Config::Split => (
                read(&self.mmio, REFGEN_REG_BG_CTRL)?,
                read(&self.mmio, REFGEN_REG_BIAS_EN)?,
            ),
            Config::Kona => (read(&self.mmio, REFGEN_REG_PWRDWN_CTRL5)?, 0),
        };
        Ok(Snapshot::decode(self.cfg, control, bias))
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized), snapshot: Snapshot) {
        enter(
            h,
            &mut self.state,
            if snapshot.enabled() {
                State::Enabled
            } else {
                State::Disabled
            },
        );
    }
    /// Snapshot possible proxy votes before taking over the supply.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<Snapshot> {
        if self.boot.is_some() {
            return Err(Invalid::State.into());
        }
        let current = self.status()?;
        self.boot = Some(current);
        self.finish(h, current);
        Ok(current)
    }
    fn field(&self, r: Reg<u32>, mask: u32, value: u32) -> Result<()> {
        let old = read(&self.mmio, r)?;
        if old & mask != value {
            self.mmio.write(r, (old & !mask) | value);
            if read(&self.mmio, r)? & mask != value {
                return Err(Fault::Readback(r.offset).into());
            }
        }
        Ok(())
    }
    fn program(&self, s: Snapshot) -> Result<()> {
        if s.layout == Config::Kona {
            return self.field(REFGEN_REG_PWRDWN_CTRL5, REFGEN_PWRDWN_CTRL5_MASK, s.control);
        }
        let control = || self.field(REFGEN_REG_BG_CTRL, REFGEN_BG_CTRL_MASK, s.control);
        let bias = || self.field(REFGEN_REG_BIAS_EN, REFGEN_BIAS_EN_MASK, s.bias);
        // linux: refgen_enable, refgen_disable. Start the bandgap first
        // when enabling. Remove bias before disabling the bandgap.
        if s.enabled() {
            control()?;
            bias()
        } else {
            bias()?;
            control()
        }
    }
    fn apply(&mut self, h: &(impl Diag + ?Sized), snapshot: Snapshot) -> Result<()> {
        if let Err(e) = self.program(snapshot) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        Ok(())
    }
    /// Resolve the hardware to the requested state, including after failure.
    pub fn set_enabled(&mut self, h: &(impl Diag + ?Sized), enable: bool) -> Result<()> {
        if self.boot.is_none() {
            return Err(Invalid::State.into());
        }
        let target = Snapshot::request(self.cfg, enable);
        self.apply(h, target)?;
        self.finish(h, target);
        Ok(())
    }
    /// Restore the exact handoff fields.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let boot = self.boot.ok_or(Invalid::State)?;
        self.apply(h, boot)?;
        self.boot = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<B: ?Sized, M: Mmio> regulator::Level<B> for Controller<M> {
    type Error = Error;
    fn level<H: Diag + Sleep + ?Sized>(
        &mut self,
        _b: &mut B,
        h: &H,
        level: u16,
    ) -> impl Future<Output = Result<()>> {
        core::future::ready(match level {
            0 | 1 => self.set_enabled(h, level != 0),
            _ => Err(Invalid::Level(level).into()),
        })
    }
}
