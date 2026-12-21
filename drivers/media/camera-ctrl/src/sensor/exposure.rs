//! IMX858 long and staggered integration.
//!
//! linux: imx858mipiraw_Sensor.c (static_ctx and HDR_RAW_STAGGER),
//! imx858_custom1_setting and adaptor-subdrv-ctrl.c (set_long_exposure,
//! set_shutter_frame_length, set_multi_shutter_frame_length and
//! write_frame_length). Inputs are coarse line counts, after any
//! mode-specific fine-integration and exposure compensation.
use super::{Chip, Controls, Gain, Mode, Program};
use crate::{Invalid, Result, Unsupported};
use csi2::Raw;

/// One integration and its gain in a staggered capture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Integration {
    /// Requested whole line periods. In [Applied::secondary] this is
    /// the coarse-integration register in double-line units.
    pub lines: u16,
    /// Per-image analogue and digital gains.
    pub gain: Gain,
}

/// A complete frame request. Changes between staggered and ordinary
/// readout require a stopped sensor and the matching mode table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Exposure {
    /// Explicit period and integration. Available on all supported parts.
    Single(Controls),
    /// IMX858 free-running capture. Above the native integration limit
    /// use the coarse shift field and allow automatic frame extension.
    /// Incompatible with MCSS external synchronization.
    Long {
        /// Integration before shifting, in line periods.
        lines: u32,
        /// Primary gain pair.
        gain: Gain,
    },
    /// IMX858 two-image staggered RAW10 readout (FDOL). Use full
    /// line counts for all three lengths and [Mode::minimum_frame].
    Staggered {
        /// Mode-specific readout time for both images, in lines.
        readout: u16,
        /// Primary integration.
        long: Integration,
        /// Secondary integration.
        short: Integration,
    },
}

impl From<Controls> for Exposure {
    fn from(value: Controls) -> Self {
        Self::Single(value)
    }
}

/// Quantized settings of a complete program. Automatic extension can
/// increase the physical interval beyond the programmed frame length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Applied {
    primary: Controls,
    shift: u8,
    secondary: Option<Integration>,
    readout: u16,
}

impl Applied {
    // linux: extend_frame_length and set_dummy. Staggered operation
    // needs both the final short readout and its line margins. Round up
    // the added time and retain at least the requested extra duration.
    pub(super) fn extend(self, lines: u16) -> Result<Self> {
        if self.shift != 0 {
            return Err(Invalid::Exposure.into());
        }
        let limits = Chip::Imx858.limits();
        let mut n = u32::from(self.frame_lines()) + u32::from(lines);
        let mut extended = self;
        if let Some(short) = self.short_lines() {
            let overlap = u32::from(self.readout) + u32::from(short) + 3 * u32::from(limits.margin);
            n = n.max(overlap).next_multiple_of(8);
        } else {
            n = n.next_multiple_of(4);
        }
        if n > u32::from(limits.frame) {
            return Err(Invalid::Exposure.into());
        }
        extended.primary.frame = if self.staggered() {
            (n / 2) as u16
        } else {
            n as u16
        };
        Ok(extended)
    }

    pub(super) const fn single(primary: Controls) -> Self {
        Self {
            primary,
            shift: 0,
            secondary: None,
            readout: 0,
        }
    }
    /// Programmed frame and coarse registers and primary gain request.
    pub const fn primary(self) -> Controls {
        self.primary
    }
    /// Programmed short coarse register and gain request in staggered mode.
    pub const fn secondary(self) -> Option<Integration> {
        self.secondary
    }
    /// Coarse integration shift, 0 to 7.
    pub const fn shift(self) -> u8 {
        self.shift
    }
    /// True for two-image readout.
    pub const fn staggered(self) -> bool {
        self.secondary.is_some()
    }
    /// Sensor-controlled frame extension requested.
    pub const fn automatic(self) -> bool {
        self.staggered() || self.shift != 0
    }
    /// Primary integration in line periods including coarse shift.
    pub const fn long_lines(self) -> u32 {
        (self.primary.exposure as u32) << if self.staggered() { 1 } else { self.shift }
    }
    /// Secondary integration in line periods for staggered readout.
    pub const fn short_lines(self) -> Option<u16> {
        match self.secondary {
            Some(short) => Some(short.lines * 2),
            None => None,
        }
    }
    /// Programmed frame length in line periods before hardware extension.
    pub const fn frame_lines(self) -> u16 {
        if self.staggered() {
            self.primary.frame * 2
        } else {
            self.primary.frame
        }
    }
}

impl Exposure {
    /// Build and validate the entire frame program without bus effects.
    /// Supply the previous confirmed settings when streaming. A shorter
    /// second integration can require extra blanking in the new frame.
    pub fn program(self, chip: Chip, mode: Mode, previous: Option<Applied>) -> Result<Program> {
        let staggered = matches!(self, Self::Staggered { .. });
        if previous.is_some_and(|p| p.staggered() != staggered) {
            return Err(Invalid::Mode.into());
        }
        let prior = previous.map(Applied::frame_lines);
        match self {
            Self::Single(c) => c.program(chip, mode, prior),
            _ if chip != Chip::Imx858 => Err(Unsupported::Control.into()),
            Self::Long { lines, gain } => {
                mode.validate(chip)?;
                let (exposure, shift) = shifted(lines)?;
                let mut settings = Controls {
                    frame: mode.minimum_frame,
                    exposure,
                    gain,
                };
                if shift == 0 {
                    settings.frame = settings.frame.max(exposure + chip.limits().margin);
                    return settings.program(chip, mode, prior);
                }
                Program::imx858(Applied {
                    shift,
                    ..Applied::single(settings)
                })
            }
            Self::Staggered {
                readout,
                long,
                short,
            } => {
                mode.validate(chip)?;
                if mode.depth != Raw::Bits10
                    || previous.is_some_and(|p| readout != p.readout)
                    || readout < 2 * mode.height
                    || mode.minimum_frame < 2 * mode.height
                    || mode
                        .image_rate(mode.minimum_frame, 2)
                        .is_none_or(|bps| bps > mode.link.bits_per_second())
                {
                    return Err(Invalid::Mode.into());
                }
                let last = previous.and_then(Applied::short_lines).unwrap_or(0);
                let (frame, exposure, lines) =
                    dual(mode.minimum_frame, readout, long.lines, short.lines, last)?;
                Program::imx858(Applied {
                    primary: Controls {
                        frame,
                        exposure,
                        gain: long.gain,
                    },
                    shift: 0,
                    secondary: Some(Integration {
                        lines,
                        gain: short.gain,
                    }),
                    readout,
                })
            }
        }
    }
}

// linux: set_long_exposure uses a strict inequality at intermediate
// shifts, with the full register range available at the last shift.
pub(super) fn shifted(lines: u32) -> Result<(u16, u8)> {
    let limits = Chip::Imx858.limits();
    let max = u32::from(limits.frame - limits.margin);
    if !(u32::from(limits.minimum)..=max << 7).contains(&lines) {
        return Err(Invalid::Exposure.into());
    }
    let mut shift = 0;
    if lines > max {
        shift = 1;
        while shift < 7 && lines.div_ceil(1 << shift) >= max {
            shift += 1;
        }
    }
    Ok((lines.div_ceil(1 << shift) as u16, shift))
}

// linux: set_multi_shutter_frame_length. FDOL enforces the previous
// short + new long, new short + long and non-overlapping readout
// constraints. All arithmetic remains in full lines until the end.
pub(super) fn dual(
    minimum: u16,
    readout: u16,
    long: u16,
    short: u16,
    last: u16,
) -> Result<(u16, u16, u16)> {
    let limits = Chip::Imx858.limits();
    if long < short || short < limits.minimum {
        return Err(Invalid::Exposure.into());
    }
    let margin = u32::from(limits.margin);
    let long = u32::from(long).next_multiple_of(8);
    let short = u32::from(short).next_multiple_of(8);
    let last = u32::from(last);
    let integration = long + last.max(short) + 4 * margin;
    let overlap = u32::from(readout) + margin + last.saturating_sub(short);
    let total = u32::from(minimum)
        .max(integration)
        .max(overlap)
        .next_multiple_of(8);
    if total > u32::from(limits.frame) {
        return Err(Invalid::Exposure.into());
    }
    Ok(((total / 2) as u16, (long / 2) as u16, (short / 2) as u16))
}
