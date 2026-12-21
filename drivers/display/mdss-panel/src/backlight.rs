//! SDE brightness mapping and DSI backlight scaling.
//!
//! Linux `sde_backlight_device_update_status` converts the requested
//! brightness to a panel level. `dsi_display_set_backlight` applies
//! two separate fixed-point gains before reaching the external WLED
//! converter or the DCS brightness command.

use crate::{Controller, Error, Invalid, Result};
use hw::Sleep;

/// Requested brightness and the corresponding hardware level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// Backlight-class brightness.
    pub brightness: u16,
    /// Raw controller level.
    pub level: u16,
}

/// Two segments from zero to normal level, then to peak level.
/// Supply the actual electrical limits for this display.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Curve {
    /// Top of the normal segment.
    pub normal: Point,
    /// Top of the extended range. Equal to `normal` for one segment.
    pub peak: Point,
}

/// Runtime backlight constraints supplied by the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scale {
    /// Thermal ceiling in brightness units, applied before conversion.
    pub thermal: u16,
    /// BL_SCALE gain with unity at 1024.
    pub gain: u16,
    /// SV_BL_SCALE gain with unity at 65535.
    pub sv: u16,
}

impl Scale {
    /// Full brightness, neither gain attenuated.
    pub const FULL: Self = Self {
        thermal: u16::MAX,
        gain: 1024,
        sv: u16::MAX,
    };
    /// Apply the two gains with truncation after each step, as in
    /// Linux. Scaling can blank a previously nonzero level.
    #[must_use]
    pub fn apply(self, level: u16) -> u16 {
        let first = u32::from(level) * u32::from(self.gain.min(1024)) / 1024;
        (first * u32::from(self.sv) / u32::from(u16::MAX)) as u16
    }
}

impl Curve {
    /// One-to-one mapping up to the given maximum.
    pub const fn identity(maximum: u16) -> Self {
        let point = Point {
            brightness: maximum,
            level: maximum,
        };
        Self {
            normal: point,
            peak: point,
        }
    }
    /// Saturate the request and interpolate in the normal or extended
    /// range. Invalid limits fail before the first-light delay.
    pub fn level(self, brightness: u16, scale: Scale) -> Result<u16> {
        let a = self.normal;
        let b = self.peak;
        if a.brightness == 0
            || a.level == 0
            || b.brightness < a.brightness
            || b.level < a.level
            || (a.brightness == b.brightness && a.level != b.level)
        {
            return Err(Error::Invalid(Invalid::Level));
        }
        let x = brightness.min(b.brightness).min(b.level).min(scale.thermal);
        let out = if x <= a.brightness {
            (u32::from(x) * u32::from(a.level) / u32::from(a.brightness)) as u16
        } else {
            // Linux oplus_display_private_api.c, interpolate. Both
            // correction terms have the same sign on this segment.
            // Work with unsigned magnitudes and widen before products.
            let span = u64::from(b.brightness - a.brightness);
            let rise = u64::from(b.level - a.level);
            let d = u64::from(x - a.brightness);
            let twice = 2 * rise * d / span;
            let correction = (2 * d * (span - d)).checked_div(rise).unwrap_or(0) / span;
            let raw = twice.div_ceil(2) + correction;
            a.level + raw.min(rise) as u16
        };
        Ok(scale.apply(if x != 0 { out.max(1) } else { 0 }))
    }
}

impl Controller<'_> {
    /// Convert a brightness request and wait for any required first
    /// nonzero delay. Pass the result to the caller's external WLED
    /// controller or [`Self::brightness`] on an internal DCS path.
    /// Send zero directly to the external converter on a panel fault.
    pub async fn prepare_level(
        &mut self,
        h: &(impl Sleep + ?Sized),
        brightness: u16,
        curve: Curve,
        scale: Scale,
    ) -> Result<u16> {
        self.running()?;
        let level = curve.level(brightness, scale)?;
        if self.cfg.dcs_light.is_some_and(|(_, max)| level > max) {
            return Err(Error::Invalid(Invalid::Level));
        }
        if level != 0 {
            self.prepare_light(h).await?;
        }
        Ok(level)
    }
}
