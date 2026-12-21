//! Serialized pad programming and LPASS service transitions.
//! linux: lpi_gpio_set_mux, lpi_config_set and lpi_notifier_service_cb.
use crate::{
    Direction, Error, Fault, Invalid, Pad, Pull, Result, Setting, Settings, Slew, Unsupported,
    error::{LAYOUT, STATE},
    regs::{Control, GPIO_CFG, GPIO_VALUE, PADS, SLEW, STRIDE, Value},
};
use core::time::Duration;
use gpio::Gpio;
use hw::{Diag, Mmio, Reg, Sleep, lifecycle::enter, wait::delay};
/// LPASS audio service timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// AVS stabilization after a subsystem restart.
    pub restart: Duration,
}

impl Timeouts {
    /// Linux audio service restart delay.
    pub const LINUX: Self = Self {
        restart: hw::time::ms(100),
    };
}
/// Caller-assigned pads and LPASS timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Logical pin table.
    pub pads: &'a [Pad],
    /// Service timing.
    pub timeouts: Timeouts,
}

impl<'a> Config<'a> {
    /// Select the Linux stabilization delay.
    pub const fn new(pads: &'a [Pad]) -> Self {
        Self {
            pads,
            timeouts: Timeouts::LINUX,
        }
    }
    fn check(self, aux: bool) -> Result<()> {
        if self.pads.is_empty() || self.pads.len() > PADS {
            return Err(LAYOUT);
        }
        for (i, &pad) in self.pads.iter().enumerate() {
            pad.check(&self.pads[..i], aux)?;
        }
        Ok(())
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mappings and descriptors checked.
    Attached,
    /// Pad access permitted.
    Running,
    /// LPASS service unavailable.
    Offline,
    /// Waiting for the audio subsystem and restoring pins.
    Restoring,
    /// Pins released.
    Stopped,
    /// Reset and recovery required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Offline => Stopped,
        Restoring => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Pad snapshot. Keep the same descriptor order across restarts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    pin: u8,
    pad: Pad,
    control: Control,
    value: Value,
    slew: Option<u8>,
}
impl Snapshot {
    /// Logical pin index.
    pub const fn pin(self) -> u8 {
        self.pin
    }
    /// Physical input when sampled, including for an output pad.
    pub const fn level(self) -> bool {
        self.value.get(Value::INPUT) != 0
    }
    /// Output latch, including when the driver is disabled.
    pub const fn latch(self) -> bool {
        self.value.get(Value::OUTPUT) != 0
    }
    /// Decode the sampled pad controls.
    pub const fn settings(self) -> Settings {
        Settings {
            mux: self.control.get(Control::FUNCTION) as u8,
            pull: Pull::decode(self.control.get(Control::PULL)),
            drive_ma: ((self.control.get(Control::OUT_STRENGTH) + 1) * 2) as u8,
            direction: if self.control.get(Control::OE) != 0 {
                Direction::Output(self.latch())
            } else {
                Direction::Input
            },
            slew: self.slew,
        }
    }
}
fn read<M: Mmio>(io: &M, reg: Reg<u32>) -> Result<u32> {
    let raw = io.read(reg);
    if raw == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(raw)
    }
}
impl Pad {
    const fn cfg(self) -> Reg<u32> {
        GPIO_CFG.at(self.slot as usize, STRIDE)
    }
    const fn value(self) -> Reg<u32> {
        GPIO_VALUE.at(self.slot as usize, STRIDE)
    }
}
/// One LPASS pin controller and its optional slew register window.
pub struct Controller<'a, M> {
    io: M,
    aux: Option<M>,
    cfg: Config<'a>,
    state: State,
}
impl<'a, M: Mmio> Controller<'a, M> {
    /// Validate both mappings and the caller's pin table without I/O.
    pub fn new(io: M, aux: Option<M>, cfg: Config<'a>) -> Result<Self> {
        cfg.check(aux.is_some())?;
        Ok(Self {
            io,
            aux,
            cfg,
            state: State::Attached,
        })
    }
    /// Current service state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Pad descriptors and timing.
    pub const fn config(&self) -> Config<'a> {
        self.cfg
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn lookup(&self, pin: u8) -> Result<Pad> {
        self.cfg
            .pads
            .get(usize::from(pin))
            .copied()
            .ok_or(Error::Invalid(Invalid::Pin(pin)))
    }
    fn pad(&self, pin: u8) -> Result<Pad> {
        self.running()?;
        self.lookup(pin)
    }
    /// Check access to the first assigned pad. Hold the LPASS hardware
    /// clock vote from here until access is suspended or stopped.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        let result = read(&self.io, self.cfg.pads[0].cfg()).map(|_| ());
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    fn auxiliary(&self, pad: Pad, word: u16) -> Result<(&M, Reg<u32>, u32)> {
        let aux = self.aux.as_ref().ok_or(LAYOUT)?;
        let reg = SLEW.at(usize::from(word), 4);
        let raw = aux.read(reg);
        // A packed slew word can legitimately contain sixteen 3s.
        if raw == u32::MAX {
            read(&self.io, pad.cfg())?;
        }
        Ok((aux, reg, raw))
    }
    /// Snapshot the hardware fields. Shared slew words are saved one
    /// two-bit field at a time to avoid restoring neighboring settings.
    pub fn save(&self, pin: u8) -> Result<Snapshot> {
        let pad = self.pad(pin)?;
        let control = Control(read(&self.io, pad.cfg())?);
        let value = Value(read(&self.io, pad.value())?);
        let slew = match pad.slew {
            None => None,
            Some(s @ Slew::Local(_)) => Some(s.extract(control.0)?),
            Some(s @ Slew::Auxiliary { word, .. }) => {
                Some(s.extract(self.auxiliary(pad, word)?.2)?)
            }
        };
        Ok(Snapshot {
            pin,
            pad,
            control,
            value,
            slew,
        })
    }
    fn latch(&self, pin: u8, pad: Pad, on: bool) -> Result<()> {
        let old = Value(read(&self.io, pad.value())?);
        self.drive(pin, pad, old, on)
    }
    fn drive(&self, pin: u8, pad: Pad, old: Value, on: bool) -> Result<()> {
        let next = old.with(Value::OUTPUT, u32::from(on));
        if next != old {
            self.io.write(pad.value(), next.0);
            let got = Value(read(&self.io, pad.value())?);
            if got.get(Value::OUTPUT) != u32::from(on) {
                return Err(Error::Device(Fault::Readback(pin)));
            }
        }
        Ok(())
    }
    /// Change only the mux. When taking over a driven pin as GPIO,
    /// copy the sampled physical level into the output latch first.
    pub fn select(&mut self, pin: u8, mux: u8) -> Result<()> {
        let pad = self.pad(pin)?;
        if !pad.supports(mux) {
            return Err(Error::Unsupported(Unsupported::Function(mux)));
        }
        let old = Control(read(&self.io, pad.cfg())?);
        if old.get(Control::FUNCTION) == u32::from(mux) {
            return Ok(());
        }
        if mux == 0 && old.get(Control::OE) != 0 {
            let value = Value(read(&self.io, pad.value())?);
            self.drive(pin, pad, value, value.get(Value::INPUT) != 0)?;
        }
        self.io
            .write(pad.cfg(), old.with(Control::FUNCTION, u32::from(mux)).0);
        self.verify(pin, pad, Control::FUNCTION, u32::from(mux))
    }
    fn verify(&self, pin: u8, pad: Pad, field: hw::Field<u32>, expected: u32) -> Result<()> {
        if Control(read(&self.io, pad.cfg())?).get(field) != expected {
            return Err(Error::Device(Fault::Readback(pin)));
        }
        Ok(())
    }
    fn update(
        &self,
        pin: u8,
        pad: Pad,
        settings: Settings,
        restore_latch: Option<bool>,
    ) -> Result<()> {
        let old = read(&self.io, pad.cfg())?;
        let mut next = settings.control(old)?;
        if let Some(v) = settings.slew {
            let loc = pad.slew.ok_or(Error::Unsupported(Unsupported::Slew))?;
            match loc {
                Slew::Local(_) => next = loc.insert(next, v)?,
                Slew::Auxiliary { word, .. } => {
                    let (aux, reg, raw) = self.auxiliary(pad, word)?;
                    let changed = loc.insert(raw, v)?;
                    if raw != changed {
                        aux.write(reg, changed);
                        if loc.extract(self.auxiliary(pad, word)?.2)? != v {
                            return Err(Error::Device(Fault::Readback(pin)));
                        }
                    }
                }
            }
        }
        // Populate the output latch before asserting OE. An input snapshot
        // restores its latent output only after the driver is disabled.
        if let Direction::Output(high) = settings.direction {
            self.latch(pin, pad, high)?;
        }
        if next != old {
            self.io.write(pad.cfg(), next);
            let readback = read(&self.io, pad.cfg())?;
            let mask = match pad.slew {
                Some(Slew::Local(bit)) => 0x3ff | (3 << bit),
                _ => 0x3ff,
            };
            if (next ^ readback) & mask != 0 {
                return Err(Error::Device(Fault::Readback(pin)));
            }
        }
        if settings.direction == Direction::Input
            && let Some(high) = restore_latch
        {
            self.latch(pin, pad, high)?;
        }
        Ok(())
    }
    /// Program direction, bias, drive, slew and function.
    pub fn configure(&mut self, pin: u8, settings: Settings) -> Result<()> {
        let pad = self.pad(pin)?;
        settings.check(pad)?;
        self.update(pin, pad, settings, None)
    }
    /// Verify an entire group before changing any pad. A bus failure
    /// can still interrupt programming. Keep snapshots for recovery.
    pub fn apply(&mut self, group: &[Setting]) -> Result<()> {
        self.check_group(group)?;
        for s in group {
            self.update(s.pin, self.lookup(s.pin)?, s.settings, None)?;
        }
        Ok(())
    }
    pub(crate) fn check_group(&self, group: &[Setting]) -> Result<()> {
        self.running()?;
        for (i, s) in group.iter().enumerate() {
            s.settings.check(self.lookup(s.pin)?)?;
            if group[..i].iter().any(|p| p.pin == s.pin) {
                return Err(Error::Invalid(Invalid::Duplicate));
            }
        }
        Ok(())
    }
    pub(crate) fn validate(&self, saved: &[Snapshot]) -> Result<()> {
        for (i, s) in saved.iter().enumerate() {
            if self.lookup(s.pin)? != s.pad {
                return Err(Error::Invalid(Invalid::Snapshot));
            }
            if saved[..i].iter().any(|p| p.pin == s.pin) {
                return Err(Error::Invalid(Invalid::Duplicate));
            }
        }
        Ok(())
    }
    pub(crate) fn replay(&self, saved: &[Snapshot]) -> Result<()> {
        for s in saved {
            self.update(s.pin, s.pad, s.settings(), Some(s.latch()))?;
        }
        Ok(())
    }
    /// Restore all fields of one pin, including its output latch.
    pub fn restore(&mut self, snapshot: Snapshot) -> Result<()> {
        self.running()?;
        self.validate(&[snapshot])?;
        self.replay(&[snapshot])
    }
    /// Block access immediately when the DSP service goes down. No I/O.
    pub fn offline<H: Diag + ?Sized>(&mut self, h: &H) {
        enter(h, &mut self.state, State::Offline);
    }
    /// After the service comes up and power is restored, wait for AVS,
    /// check access and replay saved pin states in slice order.
    pub async fn resume<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        saved: &[Snapshot],
    ) -> Result<()> {
        if !matches!(self.state, State::Offline | State::Failed) {
            return Err(STATE);
        }
        self.validate(saved)?;
        enter(h, &mut self.state, State::Restoring);
        delay(h, self.cfg.timeouts.restart).await;
        let result = read(&self.io, self.cfg.pads[0].cfg()).and_then(|_| self.replay(saved));
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Restore supplied boot snapshots and block further pad access.
    /// Pass an empty slice to leave hardware as configured.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H, boot: &[Snapshot]) -> Result<()> {
        self.running()?;
        self.validate(boot)?;
        let result = self.replay(boot);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
}
impl<M: Mmio> Gpio for Controller<'_, M> {
    type Pin = u8;
    type Error = Error;
    #[inline]
    fn get(&self, pin: u8) -> Result<bool> {
        let pad = self.pad(pin)?;
        Ok(Value(read(&self.io, pad.value())?).get(Value::INPUT) != 0)
    }
    #[inline]
    fn set(&mut self, pin: u8, high: bool) -> Result<()> {
        let pad = self.pad(pin)?;
        let cfg = Control(read(&self.io, pad.cfg())?);
        if cfg.get(Control::FUNCTION) != 0 || cfg.get(Control::OE) == 0 {
            return Err(Error::Invalid(Invalid::Output));
        }
        self.latch(pin, pad, high)
    }
}
