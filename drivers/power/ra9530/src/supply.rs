//! Wireless programmable supply and high-power FOD selection.
//! linux: p9221_set_property, p9221_write_fod and check_hpp_fod_level.
use crate::{
    Capabilities, Controller, Fault, Invalid, Mode, Result, State,
    regs::{FOD, OVSET},
};
use charger::{Envelope, Input, Limits, Point, Source};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::I2c;

/// A voltage band of coil-specific foreign-object coefficients.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Band<'a> {
    /// Exclusive upper threshold in microvolts.
    pub upper_uv: u32,
    /// Coefficients for proprietary power.
    pub bytes: &'a [u8],
}
/// Authorized calibration. One base profile and up to eight
/// contiguous, strictly ordered high-power bands of equal length.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tables<'a> {
    base: &'a [u8],
    bands: &'a [Band<'a>],
}
const HIGH: u32 = 12_000_000;
const HYSTERESIS: u32 = 100_000;
impl<'a> Tables<'a> {
    /// Use an empty band list for a single approved profile.
    pub fn new(base: &'a [u8], bands: &'a [Band<'a>]) -> Result<Self> {
        if !(1..=16).contains(&base.len()) || bands.len() > 8 {
            return Err(Invalid::Fod.into());
        }
        let mut last = HIGH;
        for band in bands {
            if band.upper_uv <= last || band.bytes.len() != base.len() {
                return Err(Invalid::Fod.into());
            }
            last = band.upper_uv;
        }
        Ok(Self { base, bands })
    }
    /// Select a band using 100 mV hysteresis around the previously
    /// applied boundaries. `None` selects the base table.
    pub fn select(self, uv: u32, previous: Option<usize>) -> Result<Option<usize>> {
        if previous.is_some_and(|v| v >= self.bands.len()) {
            return Err(Invalid::Fod.into());
        }
        if uv <= HIGH || self.bands.is_empty() {
            return Ok(None);
        }
        for (index, band) in self.bands.iter().enumerate() {
            let ceiling = threshold(band.upper_uv, index, previous);
            if uv < ceiling {
                return Ok(Some(index));
            }
        }
        Err(Invalid::Fod.into())
    }
    /// Look up the selected coefficients.
    pub fn coefficients(self, index: Option<usize>) -> Result<&'a [u8]> {
        if let Some(i) = index {
            return self
                .bands
                .get(i)
                .map(|b| b.bytes)
                .ok_or(Invalid::Fod.into());
        }
        Ok(self.base)
    }
}
pub(crate) fn threshold(upper: u32, index: usize, previous: Option<usize>) -> u32 {
    if previous == Some(index) {
        upper.saturating_add(HYSTERESIS)
    } else if previous.is_some_and(|v| v.checked_sub(1) == Some(index)) {
        upper.saturating_sub(HYSTERESIS)
    } else {
        upper
    }
}
fn point((mv, ma): (u16, u16)) -> Point {
    Point {
        uv: u32::from(mv) * 1000,
        ua: u32::from(ma) * 1000,
    }
}
fn budget(
    c: &Controller,
    mode: Mode,
    peer: Capabilities,
    limits: Limits,
    tables: Tables<'_>,
) -> Result<Envelope> {
    if !matches!(mode, Mode::Extended | Mode::Proprietary)
        || mode != Mode::Proprietary && !tables.bands.is_empty()
    {
        return Err(Invalid::State.into());
    }
    let (_, ovp) = mode.protection().ok_or(Invalid::State)?;
    let mut ceiling = u32::from(c.cfg.max_output_mv.min(ovp - 1)) * 1000;
    if let Some(last) = tables.bands.last() {
        ceiling = ceiling.min(last.upper_uv - 1);
    }
    let limits = limits.intersect(Limits {
        max_uv: ceiling,
        max_ua: u32::from(c.cfg.max_input_ma) * 1000,
        max_uw: peer.negotiated_mw.min(c.cfg.max_power_mw) * 1000,
    });
    Ok(Envelope {
        input: Input::Wireless,
        min_uv: 3_520_000,
        step_uv: 10_000,
        step_ua: 1_000,
        limits,
    })
}
/// Borrow a calibrated receiver for direct charging. Keep the charging
/// path isolated while binding. The fallback is the existing verified
/// setting. Rebind after a mode, transmitter or authorization change.
pub struct Supply<'a, 'f> {
    controller: &'a mut Controller,
    peer: Capabilities,
    mode: Mode,
    envelope: Envelope,
    fixed: Point,
    current: Point,
    tables: Tables<'f>,
    band: Option<usize>,
    valid: bool,
}
impl<'a, 'f> Supply<'a, 'f> {
    /// Adopt the current output as the fixed fallback. Confirm mode,
    /// calibrated power, transmitter identity, protection and FOD.
    pub async fn bind<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        controller: &'a mut Controller,
        b: &mut B,
        h: &H,
        limits: Limits,
        tables: Tables<'f>,
    ) -> Result<Self> {
        if controller.state() != State::Receiving {
            return Err(Invalid::State.into());
        }
        let mode = controller.profile.ok_or(Invalid::State)?;
        let peer = controller.capabilities(b, h).await?;
        let envelope = budget(controller, mode, peer, limits, tables)?;
        let fixed = point(controller.settings(b, h).await?);
        if !envelope.allows(fixed) {
            return Err(Invalid::Limits.into());
        }
        let band = tables.select(fixed.uv, None)?;
        let supply = Self {
            controller,
            peer,
            mode,
            envelope,
            fixed,
            current: fixed,
            tables,
            band,
            valid: true,
        };
        supply.verify(b, h).await?;
        Ok(supply)
    }
    /// Identity and granted power at bind time.
    pub const fn peer(&self) -> Capabilities {
        self.peer
    }
    /// Confirmed fallback for leaving direct charge.
    pub const fn fixed(&self) -> Point {
        self.fixed
    }
    /// Read-only access for telemetry and interrupt snapshots.
    pub fn controller(&self) -> &Controller {
        self.controller
    }
    /// Maximum available programmable window.
    pub fn window(&self) -> Result<Envelope> {
        if self.valid && self.controller.state() == State::Receiving {
            Ok(self.envelope)
        } else {
            Err(Invalid::State.into())
        }
    }
    async fn verify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Point> {
        let c = &*self.controller;
        c.check_rx(b, h, self.mode).await?;
        let peer = c.capabilities(b, h).await?;
        if self.peer.id != peer.id
            || self.peer.manufacturer != peer.manufacturer
            || self.peer.revision != peer.revision
            || peer.negotiated_mw * 1000 < self.envelope.limits.max_uw
        {
            return Err(Fault::Peer.into());
        }
        if point(c.settings(b, h).await?) != self.current {
            return Err(Fault::Lost.into());
        }
        let (code, _) = self.mode.protection().ok_or(Invalid::State)?;
        if c.byte(b, h, OVSET).await? & 7 != code {
            return Err(Fault::Readback(OVSET).into());
        }
        let table = self.tables.coefficients(self.band)?;
        let mut bytes = [0; 16];
        c.bytes(b, h, FOD, &mut bytes[..table.len()]).await?;
        if &bytes[..table.len()] != table {
            return Err(Fault::Fod.into());
        }
        c.check_rx(b, h, self.mode).await?;
        Ok(self.current)
    }
    async fn calibration<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        band: Option<usize>,
    ) -> Result<()> {
        if self.band == band {
            return Ok(());
        }
        let c = &mut *self.controller;
        let bytes = self.tables.coefficients(band)?;
        enter(h, &mut c.state, State::Changing);
        let result = c.program_fod(b, h, bytes).await;
        c.finish(h, result, State::Receiving)?;
        self.band = band;
        Ok(())
    }
}
impl<B: I2c + ?Sized> Source<B> for Supply<'_, '_> {
    type Error = crate::Error;
    fn envelope(&self) -> Result<Envelope> {
        self.window()
    }
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: charger::Mode,
    ) -> Result<Point> {
        let next = match mode {
            charger::Mode::Fixed => self.fixed,
            charger::Mode::Programmable(p) => p,
        };
        if !self.window()?.allows(next) {
            return Err(Invalid::Limits.into());
        }
        let band = self.tables.select(next.uv, self.band)?;
        self.valid = false;
        self.verify(b, h).await?;
        if next != self.current {
            if next.uv > self.current.uv {
                self.calibration(b, h, band).await?;
            }
            self.controller
                .output(b, h, (next.uv / 1000) as u16, (next.ua / 1000) as u16)
                .await?;
            self.calibration(b, h, band).await?;
            self.current = next;
            self.verify(b, h).await?;
        }
        self.valid = true;
        Ok(next)
    }
    async fn check<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<Point> {
        self.window()?;
        self.valid = false;
        let current = self.verify(b, h).await?;
        self.valid = true;
        Ok(current)
    }
}
