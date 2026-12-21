//! Firmware governor control and thermal pressure timing.
//! Temperatures in policy tables retain the firmware's signed word representation.
use crate::{Controller, Error, Invalid, Result, Zone, wire::Op};
use hw::{Diag, Sleep};
use ipc::Rpc;
/// Proportional-integral governor parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Parameter {
    /// Proportional coefficient above setpoint.
    Over = 1,
    /// Proportional coefficient below setpoint.
    Under = 2,
    /// Integral coefficient.
    Integral = 3,
    /// Integral limit.
    Limit = 4,
    /// ECT power table offset.
    PowerOffset = 5,
    /// Governor selection bits.
    Selection = 6,
    /// Early throttling proportional coefficient.
    EarlyGain = 7,
    /// Early throttling offset.
    EarlyOffset = 8,
}

/// Governor event reporting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Tracing {
    /// Disable trace.
    Off,
    /// Circular shared trace buffer.
    Bulk,
    /// Per-interval tracing.
    Live,
}

/// Governor parameters in hardware slot order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Control temperature trip.
    pub control: u8,
    /// Optional switch-on trip.
    pub switch: Option<u8>,
    /// Five-bit IRQ stepwise gain.
    pub irq_gain: u8,
    /// Five-bit timer stepwise gain.
    pub timer_gain: u8,
    /// Integral threshold.
    pub integral_threshold: u8,
    /// Governor active.
    pub enabled: bool,
    /// Use hardware throttling.
    pub mpmm: bool,
}

impl Policy {
    /// Encode the ACPM governor qword, including the no-trip sentinel.
    pub fn bits(self) -> Result<u64> {
        if self.control >= 8
            || self.switch.is_some_and(|i| i >= 8)
            || self.irq_gain > 31
            || self.timer_gain > 31
        {
            return Err(Error::Invalid(Invalid::Governor));
        }
        Ok(u64::from_le_bytes([
            self.control,
            self.switch.unwrap_or(255),
            self.irq_gain,
            self.timer_gain,
            self.integral_threshold,
            u8::from(self.enabled),
            u8::from(self.mpmm),
            0,
        ]))
    }
}
/// Governor sampling and averaging periods.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// Governor interval in milliseconds, 10 through 100.
    pub interval_ms: u8,
    /// Thermal pressure averaging window in milliseconds, at most 1000.
    pub pressure_ms: u16,
}

impl Window {
    /// Encode an interval followed by the little-endian averaging window.
    pub const fn bits(self) -> Result<u64> {
        if self.interval_ms < 10 || self.interval_ms > 100 || self.pressure_ms > 1000 {
            return Err(Error::Invalid(Invalid::Governor));
        }
        Ok((self.interval_ms as u64) | ((self.pressure_ms as u64) << 8))
    }
}
/// Temperature to cooling state mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// Temperature in firmware units.
    pub temperature: i32,
    /// Cooling device state.
    pub state: i32,
}

impl Point {
    /// Pack both signed 32-bit values without sign extension.
    pub const fn bits(self) -> u64 {
        self.temperature.cast_unsigned() as u64 | ((self.state.cast_unsigned() as u64) << 32)
    }
    /// Decode a mapping returned by firmware.
    pub const fn from_bits(bits: u64) -> Self {
        Self {
            temperature: (bits as u32).cast_signed(),
            state: ((bits >> 32) as u32).cast_signed(),
        }
    }
}
impl Controller {
    /// Set periodic governor scheduling across all zones.
    pub async fn window<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        w: Window,
    ) -> Result<()> {
        self.global(b, h, Op::Window, w.bits()?).await
    }
    /// Configure shared trace reporting.
    pub async fn trace<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Tracing,
    ) -> Result<()> {
        self.global(b, h, Op::Trace, mode as u64).await
    }
}
impl<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized> Zone<'_, B, H> {
    /// Apply the zone's governor policy.
    pub async fn policy(&mut self, policy: Policy) -> Result<()> {
        self.set(Op::Governor, policy.bits()?).await
    }
    /// Return the requested frequency in firmware units.
    pub async fn frequency(&mut self) -> Result<u32> {
        Ok(self.send(Op::Frequency, 0, 0).await?.scalar())
    }
    /// Override this zone's timing.
    pub async fn set_window(&mut self, w: Window) -> Result<()> {
        self.set(Op::SetWindow, w.bits()?).await
    }
    /// Get the zone-specific timing.
    pub async fn window(&mut self) -> Result<Window> {
        let raw = self.send(Op::GetWindow, 0, 0).await?.scalar();
        Ok(Window {
            interval_ms: raw as u8,
            pressure_ms: (raw >> 8) as u16,
        })
    }
    /// Set a gain, threshold or selection word.
    pub async fn set_parameter(&mut self, p: Parameter, value: u32) -> Result<()> {
        self.send(Op::SetPi, p as u8, u64::from(value))
            .await
            .map(|_| ())
    }
    /// Read one PI governor parameter.
    pub async fn parameter(&mut self, p: Parameter) -> Result<u32> {
        Ok(self.send(Op::Pi, p as u8, 0).await?.data as u32)
    }
    /// Write one indexed power table entry.
    pub async fn set_power(&mut self, index: u8, power: i32) -> Result<()> {
        self.send(Op::SetPower, index, u64::from(power.cast_unsigned()))
            .await
            .map(|_| ())
    }
    /// Read one power table entry.
    pub async fn power(&mut self, index: u8) -> Result<i32> {
        Ok((self.send(Op::Power, index, 0).await?.data as u32).cast_signed())
    }
    /// Tell firmware whether the monitored hardware is powered.
    pub async fn powered(&mut self, on: bool) -> Result<()> {
        self.send(Op::PowerStatus, u8::from(on), 0)
            .await
            .map(|_| ())
    }
    /// Set control temperature step.
    pub async fn step(&mut self, step: u32) -> Result<()> {
        self.set(Op::Step, u64::from(step)).await
    }
    /// Write an entry at a firmware LUT index. Index zero starts the table.
    pub async fn set_point(&mut self, index: u8, point: Point) -> Result<()> {
        self.send(Op::SetLut, index, point.bits()).await.map(|_| ())
    }
    /// Read one cooling state entry.
    pub async fn point(&mut self, index: u8) -> Result<Point> {
        Ok(Point::from_bits(self.send(Op::Lut, index, 0).await?.data))
    }
}
