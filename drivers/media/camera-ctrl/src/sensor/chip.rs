//! Register identities and exposure constraints.
//!
//! linux: drivers/media/i2c/{imx471,ov13b10,s5kjn5}.c,
//! oplus_cam_sensor_dev.c, and the IMX858, OV02B10, GC02M1B
//! and S5KGNK sensor drivers cited in the crate README.
use super::{byte, word};
use crate::{Gate, Invalid, Register, Result, Width, Write};
use hw::time::ms;

/// Limits for the supported controls. A chosen mode may impose narrower constraints.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Largest addressable output width.
    pub width: u16,
    /// Largest addressable output height.
    pub height: u16,
    /// Largest frame-length register value in lines.
    pub frame: u16,
    /// Shortest coarse integration in lines.
    pub minimum: u16,
    /// Required gap between coarse integration and the end of frame.
    pub margin: u16,
    /// Minimum analogue multiplier in units of 1/1024.
    pub analog_min: u32,
    /// Maximum analogue multiplier in units of 1/1024.
    pub analog_max: u32,
    /// Maximum digital multiplier in units of 1/1024.
    pub digital_max: u16,
}

/// Samsung sensors with the JN5 register format. The caller verifies the register layout and selects the model and limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Isocell {
    /// Expected module identity at address zero.
    pub id: u16,
    /// Verified limits for this model.
    pub limits: Limits,
    /// Operating page selected through 0xFCFC, or no page register.
    pub page: Option<u16>,
    /// The part implements grouped parameter hold at 0x0104.
    pub group_hold: bool,
    /// Register 0x0005 reports 0xFF after the final frame completes.
    pub standby_counter: bool,
}

impl Isocell {
    /// Linux S5KJN5, normal single-exposure mode.
    pub const S5KJN5: Self = Self {
        id: 0x38e5,
        page: Some(0x4000),
        group_hold: false,
        standby_counter: true,
        limits: Limits {
            width: 8192,
            height: 6144,
            frame: u16::MAX,
            minimum: 4,
            margin: 12,
            analog_min: 1024,
            analog_max: 80 * 1024,
            digital_max: 16 * 1024,
        },
    };
}

/// Caller-selected device family. The driver reads and verifies the
/// chip ID before accepting programming tables or control requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// Sony IMX471.
    Imx471,
    /// Sony IMX858 with single, shifted and staggered exposure.
    Imx858,
    /// Sony IMX858 using the V4L2 single-exposure 3-trio RAW10
    /// controls. This shares a product ID with [Self::Imx858]. The
    /// caller selects the profile from the installed mode information.
    Imx858Linear,
    /// OmniVision OV13B10 with a 24-bit identity.
    Ov13b10,
    /// OmniVision OV02B10 with page register 0xFD.
    Ov02b10,
    /// GalaxyCore GC02M1B with page register 0xFE.
    Gc02m1b,
    /// Samsung S5KGNK binned RAW10 controls. The mode-select write
    /// includes the adjacent byte and takes ownership of the full word.
    /// Start with the default page selected, after reset.
    S5kgnk,
    /// Samsung single-exposure register layout.
    Isocell(Isocell),
}
impl Chip {
    /// Sensor register-address width.
    pub const fn address(self) -> Width {
        match self {
            Self::Ov02b10 | Self::Gc02m1b => Width::U8,
            _ => Width::U16,
        }
    }
    /// Unmasked chip identification register and expected value.
    pub const fn identity(self) -> (Register, u32) {
        match self {
            Self::Imx471 => (word(0x16), 0x0471),
            Self::Imx858 | Self::Imx858Linear => (word(0x16), 0x0858),
            Self::Ov13b10 => (Register::new(0x300a, Width::U24), 0x56_0d42),
            Self::Ov02b10 => (word(2), 0x002b),
            Self::Gc02m1b => (word(0xf0), 0x02e0),
            Self::S5kgnk => (word(0), 0x08ef),
            Self::Isocell(p) => (word(0), p.id as u32),
        }
    }
    /// Physical geometry, frame timing and gain bounds.
    pub const fn limits(self) -> Limits {
        match self {
            Self::Imx471 => Limits {
                width: 4672,
                height: 3512,
                frame: u16::MAX,
                minimum: 1,
                margin: 18,
                analog_min: 1024,
                analog_max: 16 * 1024,
                digital_max: 4095 * 4,
            },
            Self::Imx858 => Limits {
                width: 8192,
                height: 6144,
                frame: 0xfffc,
                minimum: 4,
                margin: 48,
                analog_min: 2048,
                analog_max: 1000 * 1024,
                digital_max: 16 * 1024,
            },
            // Linux imx858.c, imx858_init_controls. Single RAW10
            // exposure with a native code in 0..=960 and no digital
            // gain request. Use mode-specific clocks and blanking.
            Self::Imx858Linear => Limits {
                width: 3840,
                height: 2736,
                frame: u16::MAX,
                minimum: 4,
                margin: 48,
                analog_min: 1024,
                analog_max: 16 * 1024,
                digital_max: 1024,
            },
            Self::Ov13b10 => Limits {
                width: 4208,
                height: 3120,
                frame: 0x7fff,
                minimum: 4,
                margin: 8,
                analog_min: 1024,
                analog_max: 0x07c0 * 8,
                digital_max: 4095,
            },
            Self::Ov02b10 => Limits {
                width: 1600,
                height: 1200,
                frame: 0x7fff,
                minimum: 4,
                margin: 7,
                analog_min: 1024,
                analog_max: 15 * 1024,
                digital_max: 1024,
            },
            Self::Gc02m1b => Limits {
                width: 1600,
                height: 1200,
                frame: 0x3fff,
                minimum: 4,
                margin: 16,
                analog_min: 1024,
                analog_max: 16 * 1024,
                digital_max: 1024,
            },
            // linux: s5kgnk_init_controls. Restrict the profile to
            // single-exposure binned output and analogue gain.
            Self::S5kgnk => Limits {
                width: 4032,
                height: 3024,
                frame: u16::MAX,
                minimum: 4,
                margin: 16,
                analog_min: 1024,
                analog_max: 32 * 1024,
                digital_max: 1024,
            },
            Self::Isocell(p) => p.limits,
        }
    }
    pub(super) fn check(self) -> Result<()> {
        if let Self::Isocell(p) = self {
            let l = p.limits;
            if p.id == 0
                || p.id == u16::MAX
                || l.width == 0
                || l.height == 0
                || l.frame < l.height
                || l.minimum == 0
                || l.margin == 0
                || l.frame.saturating_sub(l.margin) < l.minimum
                || l.analog_min < 1024
                || l.analog_max < l.analog_min
                || l.analog_max > u32::from(u16::MAX) * 32
                || l.digital_max < 1024
            {
                return Err(Invalid::Mode.into());
            }
        }
        Ok(())
    }
    /// Operating bank selected for setup. S5KGNK first probes the
    /// reset bank without a write. Other banked devices also use this
    /// selector for identification.
    pub const fn select(self) -> Option<Write> {
        match self {
            Self::Ov02b10 => Some(byte(0xfd).set(0)),
            Self::Gc02m1b => Some(byte(0xfe).set(0)),
            Self::S5kgnk => Some(word(0xfcfc).set(0x4000)),
            Self::Isocell(Isocell {
                page: Some(page), ..
            }) => Some(word(0xfcfc).set(page as u32)),
            _ => None,
        }
    }
    /// Select the streaming register bank, then enable or disable
    /// streaming. The release includes the OV02B10 standby interval.
    pub const fn stream(self) -> (Option<Write>, Gate) {
        let (page, reg, on) = match self {
            Self::Ov02b10 => (Some(byte(0xfd).set(3)), byte(0xc2), 1),
            Self::Gc02m1b => (self.select(), byte(0x3e), 0x90),
            // linux: s5kgnk_enable_streams and s5kgnk_disable_streams
            Self::S5kgnk => (self.select(), word(0x100), 0x0100),
            _ => (self.select(), byte(0x100), 1),
        };
        let mut release = reg.set(0);
        if matches!(self, Self::Ov02b10) {
            release.delay = ms(70);
        }
        (
            page,
            Gate {
                enable: reg.set(on),
                release,
            },
        )
    }
    /// Group hold for cooperating sensors.
    pub const fn hold(self) -> Option<Gate> {
        match self {
            Self::Imx471
            | Self::Imx858
            | Self::Isocell(Isocell {
                group_hold: true, ..
            }) => Some(Gate {
                enable: byte(0x104).set(1),
                release: byte(0x104).set(0),
            }),
            _ => None,
        }
    }
    /// Frame counter and standby indication at 0x0005.
    pub const fn counter(self) -> bool {
        matches!(
            self,
            Self::Imx858
                | Self::Isocell(Isocell {
                    standby_counter: true,
                    ..
                })
        )
    }
    pub(super) const fn geometry(self) -> Option<(Option<Write>, Register)> {
        match self {
            Self::Ov13b10 => Some((None, word(0x3808))),
            Self::Imx471 | Self::Imx858 | Self::Imx858Linear | Self::Isocell(_) | Self::S5kgnk => {
                Some((self.select(), word(0x034c)))
            }
            Self::Gc02m1b => Some((Some(byte(0xfe).set(1)), word(0x95))),
            Self::Ov02b10 => None,
        }
    }
}
