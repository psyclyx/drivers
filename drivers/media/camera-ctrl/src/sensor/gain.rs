//! Chip gain encodings. Registers use different units even when two
//! sensors present the same coarse integration and output registers.
//!
//! linux: imx471_set_ctrl, imx858_init_controls, ov13b10_set_ctrl, s5kjn5_set_ctrl,
//! s5kgnk_init_controls, IMX858 get_gain2reg, OV02B10 and GC02M1B set_gain.
use super::Chip;
use crate::{Invalid, Result, Unsupported};

/// Requested gain. One unit represents 1/1024 of unity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gain {
    /// Analogue multiplier. GC02M1B uses a coarse stage and internal residual gain.
    pub analog: u32,
    /// Additional digital multiplier. Use 1024 if the sensor has no independent control.
    pub digital: u16,
}

/// Native register codes, including any fixed-point shifts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Codes {
    /// Analogue gain code or GC02M1B stage index.
    pub analog: u16,
    /// Digital gain code, GC02M1B residual or zero when absent.
    pub digital: u16,
}

impl Gain {
    /// No amplification on sensors that support unity gain.
    pub const UNITY: Self = Self {
        analog: 1024,
        digital: 1024,
    };
    /// Minimum legal gain pair.
    pub const fn minimum(chip: Chip) -> Self {
        Self {
            analog: chip.limits().analog_min,
            digital: 1024,
        }
    }
    /// Request a native Sony reciprocal analogue code with unity
    /// digital gain. Linux imx858_set_ctrl and imx471_set_ctrl expose
    /// this representation. Reject codes outside the selected profile.
    /// At high gain a range of multipliers encodes to the same register.
    pub fn from_sony_code(chip: Chip, code: u16) -> Result<Self> {
        if !matches!(chip, Chip::Imx471 | Chip::Imx858 | Chip::Imx858Linear) {
            return Err(Unsupported::Control.into());
        }
        if code >= 1024 {
            return Err(Invalid::Gain.into());
        }
        let analog = (1024 * 1024 / u32::from(1024 - code)).min(chip.limits().analog_max);
        let gain = Self {
            analog,
            ..Self::UNITY
        };
        if gain.encode(chip)?.analog != code {
            return Err(Invalid::Gain.into());
        }
        Ok(gain)
    }
    /// Validate both multipliers. Fractions below a native register step
    /// follow the truncation used by the corresponding sensor driver.
    #[inline]
    pub fn encode(self, chip: Chip) -> Result<Codes> {
        chip.check()?;
        let l = chip.limits();
        if self.analog < l.analog_min
            || self.analog > l.analog_max
            || self.digital < 1024
            || self.digital > l.digital_max
        {
            return Err(Invalid::Gain.into());
        }
        Ok(match chip {
            Chip::Imx471 | Chip::Imx858 | Chip::Imx858Linear => Codes {
                analog: (1024 - (1024 * 1024) / self.analog) as u16,
                digital: if chip == Chip::Imx858Linear {
                    0
                } else {
                    self.digital >> 2
                },
            },
            Chip::Ov13b10 => Codes {
                analog: ((self.analog >> 3) << 1) as u16,
                digital: self.digital,
            },
            Chip::Ov02b10 => Codes {
                analog: (self.analog >> 6) as u16,
                digital: 0,
            },
            Chip::Gc02m1b => galaxy(self.analog),
            Chip::S5kgnk | Chip::Isocell(_) => Codes {
                analog: (self.analog >> 5) as u16,
                digital: if chip == Chip::S5kgnk {
                    0
                } else {
                    self.digital >> 2
                },
            },
        })
    }
}
// Register gains in 1/1024 units, GC02M1B analogue stages 0 through 15.
// [Linux register definitions](https://github.com/OnePlusOSS/android_kernel_oneplus_mt6877/blob/1c191b2655a57bea7ae30094e1ee8cbc807a7b20/drivers/misc/mediatek/imgsensor/src/common/v1_1/gc02m1b_mipi_mono/gc02m1bmipimono_Sensor.c#L351-L366)
pub(super) const STAGES: [u16; 16] = [
    1024, 1536, 2035, 2519, 3165, 3626, 4148, 4593, 5095, 5696, 6270, 6714, 7210, 7686, 8214, 10337,
];
fn galaxy(gain: u32) -> Codes {
    let mut stage = 0;
    while stage + 1 < STAGES.len() && gain >= u32::from(STAGES[stage + 1]) {
        stage += 1;
    }
    Codes {
        analog: stage as u16,
        digital: (1024 * gain / u32::from(STAGES[stage])) as u16,
    }
}
