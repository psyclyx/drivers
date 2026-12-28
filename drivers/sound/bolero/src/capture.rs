//! Transmit and voice paths. linux: tx_macro_hw_params,
//! tx_macro_enable_dec, va_macro_enable_dec and va_macro_put_dec_enum.
use crate::{
    Bank, Controller, Detected, Family, Result, Version, Windows,
    clock::Demand,
    ctrl::gain,
    error::{BUSY, CONFLICT, INPUT, LINK, PATH_ERROR, RATE},
    rate_code,
    regs::{
        PATH, TX_INP_MUX_ADC_MUX0_CFG0, TX_INP_MUX_ADC_MUX0_CFG1, TX0_TX_PATH_CFG0,
        TX0_TX_PATH_CTL, TX0_TX_PATH_SEC2, TX0_TX_VOL_CTL, VA_BASE,
    },
};
use hw::{Diag, Mmio, Reg, Sleep, wait::delay};
use lpass_clock::Clocks;
mod adaptive;
pub use adaptive::{Adaptive, Tuning};
mod routes;
mod settle;
pub use settle::Progress;
use settle::{Active, Phase};
/// Logical microphone path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decimator {
    /// Transmit or voice.
    pub bank: Bank,
    /// Zero-based index within the bank.
    pub index: u8,
}

/// Microphone mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input {
    /// Local digital microphone, 0 through 7.
    Dmic(u8),
    /// Capture host channel, 0 through 11.
    SoundWire(u8),
}

impl Input {
    /// True for a remote source.
    pub const fn wire(self) -> bool {
        matches!(self, Self::SoundWire(_))
    }
    /// Input mux byte and source selector.
    pub const fn fields(self) -> Result<(u8, u8)> {
        match self {
            Self::Dmic(n) if n < 8 => Ok(((n + 1) << 4, 0)),
            Self::SoundWire(n) if n < 12 => Ok((n + 1, 1)),
            _ => Err(INPUT),
        }
    }
}
/// ADC mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Nominal.
    Standard,
    /// Low power.
    LowPower,
    /// High performance.
    HighPerformance,
}

/// Requested high-pass corner after startup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Corner {
    /// 4 Hz.
    Hz4,
    /// 75 Hz.
    Hz75,
    /// 150 Hz.
    Hz150,
}

/// One independently clocked decimator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capture {
    /// Destination.
    pub path: Decimator,
    /// Microphone.
    pub input: Input,
    /// Samples per second.
    pub rate: u32,
    /// Digital gain, -84 to +40.
    pub gain: i8,
    /// ADC operating mode.
    pub mode: Mode,
    /// Steady-state high-pass setting.
    pub corner: Corner,
    /// Request an upstream ADC hold release before lowering the corner.
    pub hold: bool,
    /// Optional shared button current source channel, 0 to 11, TX only.
    pub bcs: Option<u8>,
}

impl Capture {
    /// Check the hardware capacities and field encodings.
    pub fn check(self, id: Detected) -> Result<()> {
        if self.path.index >= id.paths(self.path.bank) {
            return Err(PATH_ERROR);
        }
        self.input.fields()?;
        if self.hold && !self.input.wire()
            || self
                .bcs
                .is_some_and(|n| n >= 12 || self.path.bank != Bank::Tx || !self.input.wire())
        {
            return Err(INPUT);
        }
        if rate_code(self.rate)?.1 != Family::Integer {
            return Err(RATE);
        }
        gain(self.gain)?;
        Ok(())
    }
}
pub(crate) struct Regs {
    source: Reg<u32>,
    select: Reg<u32>,
    control: Reg<u32>,
    cfg: Reg<u32>,
    gate: Reg<u32>,
    volume: Reg<u32>,
}
impl Decimator {
    fn slot(self) -> usize {
        usize::from(self.index) + if self.bank == Bank::Va { 8 } else { 0 }
    }
    pub(crate) fn regs(self) -> Regs {
        let r = |base: Reg<u32>, stride: usize| {
            let off = if self.bank == Bank::Va { VA_BASE } else { 0 };
            Reg::new(base.offset + off + usize::from(self.index) * stride)
        };
        Regs {
            source: r(TX_INP_MUX_ADC_MUX0_CFG0, 8),
            select: r(TX_INP_MUX_ADC_MUX0_CFG1, 8),
            control: r(TX0_TX_PATH_CTL, PATH),
            cfg: r(TX0_TX_PATH_CFG0, PATH),
            gate: r(TX0_TX_PATH_SEC2, PATH),
            volume: r(TX0_TX_VOL_CTL, PATH),
        }
    }
}
pub(crate) struct Paths {
    slots: [Option<Active>; 12],
    ready: bool,
}
impl Paths {
    pub(crate) const fn new() -> Self {
        Self {
            slots: [None; 12],
            ready: false,
        }
    }
    fn active(&self, path: Decimator) -> Result<Active> {
        self.slots
            .get(path.slot())
            .and_then(|a| *a)
            .filter(|a| a.settings.path == path)
            .ok_or(PATH_ERROR)
    }
    pub(crate) fn on_wire(&self) -> bool {
        self.slots.iter().flatten().any(|a| a.settings.input.wire())
    }
    fn verify(&self, c: Capture) -> Result<()> {
        if self.slots[c.path.slot()].is_some() {
            return Err(BUSY);
        }
        for a in self.slots.iter().flatten() {
            let other = a.settings;
            // One release event per ADC. An upstream release cannot
            // simultaneously respect two independent startup timers.
            if (c.hold || other.hold) && c.input == other.input {
                return Err(CONFLICT);
            }
            if let (Some(x), Some(y)) = (c.bcs, other.bcs)
                && x != y
            {
                return Err(CONFLICT);
            }
        }
        Ok(())
    }
    fn demand(&self, mut d: Demand) -> Demand {
        d.tx = self.slots[..8].iter().any(Option::is_some);
        d.va = self.slots[8..].iter().any(Option::is_some);
        d
    }
}
impl<M: Mmio> Windows<M> {
    /// Set a muted path up without its clock.
    fn select(&self, c: Capture) -> Result<()> {
        let r = c.path.regs();
        let (source, select) = c.input.fields()?;
        self.write(r.source, source);
        self.set(r.select, 3, select)?;
        self.bits(r.cfg, 0x80, !matches!(c.input, Input::SoundWire(0..=3)))?;
        self.set(r.control, 0xf, rate_code(c.rate)?.0)?;
        self.set(r.cfg, 6, (c.mode as u8) << 1)?;
        self.bits(r.control, 0x10, true)
    }
}
impl<M: Mmio> Controller<M> {
    /// Active settings for a single path. The adaptive block of codec 2.8
    /// replaces the ADC mode and high-pass corner that were asked for.
    pub fn recording(&self, path: Decimator) -> Option<Capture> {
        self.capture.active(path).ok().map(|a| a.settings)
    }
    /// Change the live decimator volume.
    pub fn record_gain(&mut self, path: Decimator, value: i8) -> Result<()> {
        self.running()?;
        let mut a = self.capture.active(path)?;
        self.io.write(path.regs().volume, gain(value)?);
        a.settings.gain = value;
        self.capture.slots[path.slot()] = Some(a);
        Ok(())
    }
    async fn unpark<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        version: Version,
        mut c: Capture,
    ) -> Result<Progress> {
        let old = self.capture.mics(self.cfg, version);
        let mut next = old;
        next.add(self.cfg, version, c);
        self.io
            .microphones(old, next, version, self.capture.ready)?;
        self.io.select(c)?;
        let mut t = self.cfg.timeouts;
        let r = c.path.regs();
        if version == Version::V2p8 && c.path.bank == Bank::Tx {
            delay(h, adaptive::SETTLE).await;
            self.io.adapt(c, self.adaptive)?;
            if self.adaptive.is_some() {
                c.mode = Mode::Standard;
                c.corner = Corner::Hz4;
            }
            if c.bcs.is_some() {
                // linux: LPASS_CDC_TX_MACRO_HS_AMIC_UNMUTE_DELAY_MS, 300 ms
                // where the other analog microphones take 100.
                t.analog *= 3;
            }
        }
        self.io.bits(r.control, 0x20, true)?;
        if !c.input.wire() {
            self.io.bits(r.gate, 1, false)?;
            delay(h, t.gate).await;
        }
        self.io.set(r.cfg, 0x60, 0x40)?;
        let start = h.now();
        self.io.set(r.gate, 3, 2)?;
        if !c.input.wire() {
            self.io.set(r.gate, 3, 0)?;
        }
        if c.path.bank == Bank::Va {
            delay(h, t.gate).await;
        }
        self.io.set(r.gate, 3, 1)?;
        delay(h, t.latch).await;
        self.io.write(r.volume, gain(c.gain)?);
        if c.bcs.is_some() {
            self.io.bits(r.cfg, 1, true)?;
        }
        let now = if c.path.bank == Bank::Va {
            h.now()
        } else {
            start
        };
        self.capture.slots[c.path.slot()] = Some(Active::new(t, c, now));
        Ok(self.progress())
    }
    /// Enable a decimator muted. Schedule the returned deadlines even
    /// for the first active path. Other starts can overlap this settling.
    pub async fn record<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        clocks: &mut C,
        h: &H,
        c: Capture,
    ) -> Result<Progress> {
        let id = self.running()?;
        c.check(id)?;
        self.check_slot(clocks)?;
        self.capture.verify(c)?;
        if c.input.wire() && self.demand.link.is_none() {
            return Err(LINK);
        }
        let mut next = self.demand;
        match c.path.bank {
            Bank::Tx => next.tx = true,
            Bank::Va => next.va = true,
        }
        self.begin(h);
        let result = async {
            self.transition(clocks, h, next).await?;
            self.unpark(h, id.version, c).await
        }
        .await;
        self.finish(h, result)
    }
    async fn park<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        version: Version,
        a: Active,
    ) -> Result<()> {
        let c = a.settings;
        let r = c.path.regs();
        self.io.bits(r.control, 0x10, true)?;
        if a.phase != Phase::Ready {
            self.io.set(r.cfg, 0x60, (c.corner as u8) << 5)?;
            self.io.set(r.gate, 3, if c.input.wire() { 2 } else { 3 })?;
            delay(h, self.cfg.timeouts.gate).await;
            self.io.set(r.gate, 3, 1)?;
        }
        self.io.bits(r.control, 0x20, false)?;
        if version == Version::V2p8 {
            self.io.bits(r.control, 0x40, true)?;
            self.io.bits(r.control, 0x40, false)?;
        }
        self.io.steps(&[(r.cfg, 6, 0), (r.control, 0x10, 0)])?;
        if version == Version::V2p8 && c.path.bank == Bank::Tx {
            self.io.set(r.control, 0xf, 4)?;
            self.io.bypass(c)?;
        }
        if c.bcs.is_some() {
            self.io.bits(r.cfg, 1, false)?;
        }
        self.io.write(r.source, 0);
        self.io.set(r.select, 3, 0)?;
        let old = self.capture.mics(self.cfg, version);
        self.capture.slots[c.path.slot()] = None;
        self.io.microphones(
            old,
            self.capture.mics(self.cfg, version),
            version,
            self.capture.ready,
        )
    }
    /// Cancel any delayed work, mute, release the microphone and
    /// recompute shared divider and clock requirements.
    pub async fn stop_recording<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        clocks: &mut C,
        h: &H,
        path: Decimator,
    ) -> Result<Progress> {
        let id = self.running()?;
        self.check_slot(clocks)?;
        let a = self.capture.active(path)?;
        if path.bank == Bank::Tx && self.uses_decimator(path.index) {
            return Err(BUSY);
        }
        self.begin(h);
        let result = async {
            self.park(h, id.version, a).await?;
            self.transition(clocks, h, self.capture.demand(self.demand))
                .await?;
            Ok(self.progress())
        }
        .await;
        self.finish(h, result)
    }
}
