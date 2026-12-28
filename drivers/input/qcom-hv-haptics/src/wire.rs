//! Settings and encodings. linux: drivers/input/misc/qcom-hv-haptics.c.
use crate::{Invalid, Result};
use spmi::Peripheral;

/// Bytes of sample memory.
pub const FIFO: u16 = 8192;
/// Samples written before a waveform starts. linux: FIFO_PRGM_INIT_SIZE.
pub const FIRST: u16 = 320;
/// Samples per threshold step.
pub const STEP: u16 = 64;
/// Highest voltage of the stage including headroom.
pub const MAX_TOTAL_MV: u16 = 11_000;
/// Limit while the charger holds the boost converter at 5 V.
pub const CLAMPED_MV: u16 = 5000;

/// The three register pages, `reg` of the device tree node in order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pages {
    /// HAPTICS_CFG.
    pub config: Peripheral,
    /// HAPTICS_PATTERN.
    pub pattern: Peripheral,
    /// HAPTICS_HBOOST.
    pub boost: Peripheral,
}
/// Shape of the drive or brake signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Shape {
    /// Square wave.
    Square = 0,
    /// Sine wave.
    Sine = 1,
    /// No modulation.
    Flat = 2,
}
/// Sample rate of a waveform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Rate {
    /// One sample per resonance period.
    Resonance = 0,
    /// Two samples per period.
    Half = 1,
    /// Four samples per period.
    Quarter = 2,
    /// Eight samples per period.
    Eighth = 3,
    /// 8 kHz.
    Khz8 = 8,
    /// 16 kHz.
    Khz16 = 9,
    /// 24 kHz.
    Khz24 = 10,
    /// 32 kHz.
    Khz32 = 11,
    /// 44.1 kHz.
    Khz44 = 12,
    /// 48 kHz.
    Khz48 = 13,
}
/// Actuator and board settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Resonance period, measured or `qcom,lra-period-us`.
    pub period_us: u16,
    /// Voltage of a constant vibration, `qcom,vmax-mv`.
    pub steady_mv: u16,
    /// Voltage before SoundWire play, `qcom,swr-brake-vmax-mv` or zero.
    pub link_mv: u16,
    /// `qcom,drv-sig-shape`.
    pub drive: Shape,
    /// `qcom,brake-sig-shape`.
    pub brake: Shape,
    /// `qcom,brake-pattern` for the open-loop brake, zeros at the end.
    pub brake_pattern: [u8; 8],
    /// `qcom,fifo-empty-threshold`.
    pub threshold: u16,
    /// Nominal coil resistance in ohm: a quarter of byte 0x75 of
    /// `hap_cfg_sdam`, which is on the other SPMI bus. Without it the
    /// headroom stays at 1.5 V. linux: haptics_get_lra_nominal_impedance.
    pub ohm: Option<u8>,
}
impl Config {
    /// Check what does not depend on the hardware.
    pub fn check(&self) -> Result<()> {
        if self.period_us < 5 || self.period_us > 20_475 {
            return Err(Invalid::Period(self.period_us).into());
        }
        // Linux rounds a value between two steps down.
        if self.threshold < STEP || self.threshold > FIFO / 100 * 45 {
            return Err(Invalid::Threshold(self.threshold).into());
        }
        Ok(())
    }
    /// TLRA_OL registers, in steps of 5 us.
    /// linux: haptics_config_openloop_lra_period.
    #[must_use]
    pub const fn period(&self) -> [u8; 2] {
        (self.period_us / 5).to_be_bytes()
    }
    /// Half periods of the brake. linux: get_brake_play_length_us.
    #[must_use]
    pub fn brake_halves(&self) -> u8 {
        let last = self.brake_pattern.iter().rposition(|&s| s != 0);
        last.map_or(0, |i| i as u8 + 1)
    }
}
/// Voltage and headroom that fit together for a coil.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Drive {
    /// Peak voltage at the coil.
    pub mv: u16,
    /// Extra voltage for the driver stage.
    pub headroom_mv: u16,
}
impl Drive {
    /// linux: haptics_set_vmax_mv.
    #[must_use]
    pub const fn new(mv: u16, ohm: u8) -> Self {
        let headroom_mv = match (ohm >= 15, mv) {
            (true, 4501..) | (false, 3501..=7000) => 1000,
            (false, 7001..) => 1500,
            _ => 500,
        };
        let room = MAX_TOTAL_MV - headroom_mv;
        Self {
            mv: if mv > room { room } else { mv },
            headroom_mv,
        }
    }
}
/// Samples to write next: whole groups of four, except at the end. A byte
/// write in the middle would pad the FIFO with zeros.
/// linux: fifo_empty_irq_handler.
#[must_use]
pub const fn refill(left: usize, space: u16) -> usize {
    if left <= space as usize {
        left
    } else {
        (space & !3) as usize
    }
}
