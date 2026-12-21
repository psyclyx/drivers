//! Static setup. linux: drivers/leds/leds-qpnp-flash-v2.c,
//! qpnp_flash_led_init_settings and qpnp_flash_led_thermal_config.
use crate::{
    Invalid, Mode, Power, Resolution, Result, Strobe,
    power::MAX_TOTAL_UA,
    regs::{
        CURRENT_MASK, FLASH_HW_STROBE_MASK, HW_SW_STROBE_SEL_BIT, REG_CURRENT_DERATE_EN,
        REG_HDRM_AUTO_MODE_CTRL, REG_ILED_GRT_THRSH, REG_ISC_DELAY, REG_LED1N2_ICLAMP_LOW,
        REG_LMH_LEVEL, REG_LPG_INPUT_CTRL, REG_MITIGATION_SEL, REG_MULTI_STROBE_CTRL,
        REG_RGLR_RAMP_RATE, REG_STROBE_CFG, REG_STROBE_CTRL, REG_THERMAL_DEBOUNCE,
        REG_THERMAL_HYSTERESIS, REG_THERMAL_RMP_DN_RATE, REG_THERMAL_THRSH1,
        REG_VPH_DROOP_DEBOUNCE, REG_VPH_DROOP_THRESHOLD, REG_WARMUP_DELAY,
    },
};
/// Limits and wiring of one populated sink.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    /// Maximum pulse current in µA.
    pub flash_ua: u32,
    /// Maximum continuous current in µA.
    pub torch_ua: u32,
    /// Maximum supported flash duration.
    pub max_ms: u16,
    /// Pulse trigger.
    pub strobe: Strobe,
    /// Preferred current step.
    pub resolution: Resolution,
    /// Programmed headroom in mV.
    pub headroom_mv: u16,
    /// Automatic tracking window in mV.
    pub window_mv: u16,
}

impl Channel {
    /// Software trigger and Linux default headroom. Supply ratings from
    /// the connected LED and thermal design.
    pub const fn software(flash_ua: u32, torch_ua: u32, max_ms: u16) -> Self {
        Self {
            flash_ua,
            torch_ua,
            max_ms,
            strobe: Strobe::Software,
            resolution: Resolution::Ua12500,
            headroom_mv: 325,
            window_mv: 100,
        }
    }
    /// HDRM_PRGM, two four-bit selectors.
    pub const fn headroom(self) -> Option<u8> {
        if self.headroom_mv < 125
            || self.headroom_mv > 500
            || !self.headroom_mv.is_multiple_of(25)
            || self.window_mv > 375
            || !self.window_mv.is_multiple_of(25)
        {
            return None;
        }
        Some(((((self.headroom_mv - 125) / 25) << 4) | (self.window_mv / 25)) as u8)
    }
    pub(crate) fn validate(self, index: usize, route: u8) -> Result<()> {
        if self.headroom().is_none() {
            return Err(Invalid::Settings.into());
        }
        if self.strobe == Strobe::Lpg && (index != 2 || route == 0) {
            return Err(Invalid::Pair.into());
        }
        if self.flash_ua != 0 && Mode::Flash(self.max_ms).timer().is_none() {
            return Err(Invalid::Duration.into());
        }
        let max = if index == 2 { 750_000 } else { 1_500_000 };
        if self.flash_ua > max
            || self.torch_ua > 500_000
            || self.flash_ua.max(self.torch_ua) < 5_000
            || [self.flash_ua, self.torch_ua]
                .into_iter()
                .any(|ua| ua != 0 && ua < 5_000)
        {
            return Err(Invalid::Current.into());
        }
        Ok(())
    }
}
/// Voltage and current mitigation request source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mitigation {
    /// No request.
    Disabled,
    /// Hardware current threshold.
    Threshold,
    /// Software-controlled.
    Software,
}

/// Overtemperature comparator and current limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Thermal {
    /// Current ceilings for OTST1, OTST2 and OTST3.
    pub limits_ua: [u32; 3],
    /// Trip temperatures in °C or preserve firmware.
    pub thresholds: [Option<u8>; 3],
    /// Slow derate code.
    pub slow: Option<u8>,
    /// Fast derate code.
    pub fast: Option<u8>,
    /// Ramp up after OTST1 clears.
    pub recover: bool,
    /// Hysteresis in 15 °C units expressed in °C.
    pub hysteresis_c: Option<u8>,
    /// Hardware debounce code.
    pub debounce: Option<u8>,
}

/// OTST1, OTST2 and OTST3 temperatures by selector.
pub const TRIPS: [[u8; 8]; 3] = [
    [85, 79, 73, 67, 109, 103, 97, 91],
    [110, 104, 98, 92, 134, 128, 122, 116],
    [125, 119, 113, 107, 149, 143, 137, 131],
];
/// Slow derate table. linux: thermal_derate_slow_table.
pub const SLOW: [u32; 8] = [128, 256, 512, 1024, 2048, 4096, 8192, 314_592];
/// Fast derate table. linux: thermal_derate_fast_table.
pub const FAST: [u16; 7] = [32, 64, 96, 128, 256, 384, 512];
impl Thermal {
    /// Three-channel derating ceilings, preserving firmware trips.
    /// linux: leds-qcom-flash.c, update_allowed_flash_current.
    pub const LINUX: Self = Self {
        limits_ua: [1_000_000, 500_000, 200_000],
        thresholds: [None; 3],
        slow: None,
        fast: None,
        recover: true,
        hysteresis_c: None,
        debounce: None,
    };
    /// Select the highest active comparator. Other status bits are masked.
    pub const fn limit(self, status: u8) -> u32 {
        if status & 4 != 0 {
            self.limits_ua[2]
        } else if status & 2 != 0 {
            self.limits_ua[1]
        } else if status & 1 != 0 {
            self.limits_ua[0]
        } else {
            MAX_TOTAL_UA
        }
    }
    fn fields(self) -> Result<[Field; 6]> {
        let [low, mid, high] = self.limits_ua;
        if low > MAX_TOTAL_UA
            || low < mid
            || mid < high
            || self.slow.is_some_and(|v| v >= 8)
            || self.fast.is_some_and(|v| v >= 7)
            || self.hysteresis_c.is_some_and(|v| v > 45 || v % 15 != 0)
            || self.debounce.is_some_and(|v| v > 3)
        {
            return Err(Invalid::Settings.into());
        }
        let mut ramp = Field(REG_THERMAL_RMP_DN_RATE, 0x80, u8::from(self.recover) << 7);
        if let Some(slow) = self.slow {
            ramp.1 |= 0x70;
            ramp.2 |= slow << 4;
        }
        if let Some(fast) = self.fast {
            ramp.1 |= 7;
            ramp.2 |= fast;
        }
        let mut fields = [
            ramp,
            Field::optional(REG_THERMAL_DEBOUNCE, 3, self.debounce),
            Field::optional(REG_THERMAL_HYSTERESIS, 3, self.hysteresis_c.map(|v| v / 15)),
            Field::NONE,
            Field::NONE,
            Field::NONE,
        ];
        for (i, temp) in self.thresholds.into_iter().enumerate() {
            if let Some(t) = temp {
                let code = TRIPS[i]
                    .iter()
                    .position(|&x| x == t)
                    .ok_or(Invalid::Settings)?;
                fields[3 + i] = Field(REG_THERMAL_THRSH1 + i as u8, 7, code as u8);
            }
        }
        Ok(fields)
    }
}
/// Converter settings, shared by all populated channels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    /// STROBE_CFG route zero through two.
    pub route: u8,
    /// Warmup in 64 µs steps.
    pub warmup_us: u16,
    /// Short detection blanking in 64 µs steps.
    pub blanking_us: u16,
    /// Detection bits for short, open and VPH droop.
    pub detectors: u8,
    /// Die temperature profile.
    pub thermal: Thermal,
    /// Up and down step times in ns.
    pub ramp_ns: [u16; 2],
    /// Input droop debounce in 8 µs steps.
    pub debounce_us: u8,
    /// Input droop hysteresis in 25 mV steps.
    pub hysteresis_mv: u8,
    /// Limit manager trigger source.
    pub lmh: Mitigation,
    /// Charger trigger source.
    pub charger: Mitigation,
    /// Limit manager request level.
    pub level: u8,
    /// LED mitigation threshold in 100 mA steps.
    pub threshold_ma: u16,
    /// Low and mid current limits for the first pair, then channel three.
    pub clamps_ua: [Option<u32>; 4],
}

impl Profile {
    /// PM6150L base settings with the three hardware fault detectors on.
    pub const LINUX: Self = Self {
        route: 0,
        warmup_us: 128,
        blanking_us: 192,
        detectors: 7,
        thermal: Thermal::LINUX,
        ramp_ns: [6400; 2],
        debounce_us: 16,
        hysteresis_mv: 50,
        lmh: Mitigation::Software,
        charger: Mitigation::Software,
        level: 0,
        threshold_ma: 1000,
        clamps_ua: [None; 4],
    };
    /// Ramp code. Valid step times double from 200 through 25600 ns.
    pub const fn ramp(ns: u16) -> Option<u8> {
        if ns < 200 || ns > 25_600 || !ns.is_multiple_of(200) || !(ns / 200).is_power_of_two() {
            return None;
        }
        Some((ns / 200).ilog2() as u8)
    }
    pub(crate) fn settings(
        self,
        power: Power,
        channels: [Option<Channel>; 3],
    ) -> Result<[Field; 24]> {
        if !channels.iter().any(Option::is_some) {
            return Err(Invalid::Channel.into());
        }
        if self.route > 2
            || self.warmup_us > 192
            || !self.warmup_us.is_multiple_of(64)
            || self.blanking_us > 192
            || !self.blanking_us.is_multiple_of(64)
            || self.detectors > 7
            || self.debounce_us > 24
            || !self.debounce_us.is_multiple_of(8)
            || self.hysteresis_mv > 75
            || !self.hysteresis_mv.is_multiple_of(25)
            || self.level > 3
            || self.threshold_ma > 3100
            || !self.threshold_ma.is_multiple_of(100)
            || power.ocp_ua == 0
            || power.led_uv == 0
        {
            return Err(Invalid::Settings.into());
        }
        let mut multi = 0;
        let mut lpg = 0;
        for (i, c) in channels.into_iter().enumerate() {
            if let Some(c) = c {
                c.validate(i, self.route)?;
                if c.strobe != Strobe::Software {
                    multi |= if i == 2 { 2 } else { 1 };
                }
                if c.strobe == Strobe::Lpg {
                    lpg = 1;
                }
            }
        }
        let ramp = Self::ramp(self.ramp_ns[0]).ok_or(Invalid::Settings)? << 4
            | Self::ramp(self.ramp_ns[1]).ok_or(Invalid::Settings)?;
        let droop = power.droop().ok_or(Invalid::Settings)? | (self.hysteresis_mv / 25) << 4;
        let [thermal, filter, hysteresis, trip1, trip2, trip3] = self.thermal.fields()?;
        let mut fields = [
            Field(REG_STROBE_CFG, 3, self.route),
            Field(REG_MULTI_STROBE_CTRL, multi, 0),
            Field(REG_LPG_INPUT_CTRL, 1, lpg),
            Field(REG_HDRM_AUTO_MODE_CTRL, 0xff, 0),
            Field(REG_ISC_DELAY, 3, (self.blanking_us / 64) as u8),
            Field(REG_WARMUP_DELAY, 3, (self.warmup_us / 64) as u8),
            Field(REG_CURRENT_DERATE_EN, 7, self.detectors),
            thermal,
            filter,
            hysteresis,
            trip1,
            trip2,
            trip3,
            Field(REG_RGLR_RAMP_RATE, 0x77, ramp),
            Field(REG_VPH_DROOP_DEBOUNCE, 3, self.debounce_us / 8),
            Field(REG_VPH_DROOP_THRESHOLD, 0x37, droop),
            Field(
                REG_MITIGATION_SEL,
                0x33,
                (self.charger as u8) << 4 | self.lmh as u8,
            ),
            Field(REG_LMH_LEVEL, 3, self.level),
            Field(REG_ILED_GRT_THRSH, 0x3f, (self.threshold_ma / 100) as u8),
            Field::NONE,
            Field::NONE,
            Field::NONE,
            Field::NONE,
            Field::NONE,
        ];
        for (i, limit) in self.clamps_ua.into_iter().enumerate() {
            if let Some(ua) = limit {
                let ch = if i < 2 {
                    channels[0].or(channels[1])
                } else {
                    channels[2]
                }
                .ok_or(Invalid::Channel)?;
                if ua < ch.resolution.ua() || ua > ch.resolution.ua() * 128 {
                    return Err(Invalid::Current.into());
                }
                fields[19 + i] = Field(
                    REG_LED1N2_ICLAMP_LOW + i as u8,
                    CURRENT_MASK,
                    (ua / ch.resolution.ua() - 1) as u8,
                );
            }
        }
        // A borrowed external strobe for channel two or three also requires
        // the primary input in active-high level mode, even if unpopulated.
        if channels[1..]
            .iter()
            .flatten()
            .any(|v| matches!(v.strobe, Strobe::Pin { .. }))
        {
            fields[23] = Field(
                REG_STROBE_CTRL,
                FLASH_HW_STROBE_MASK,
                HW_SW_STROBE_SEL_BIT | 1,
            );
        }
        Ok(fields)
    }
}
#[derive(Debug, Clone, Copy)]
pub(crate) struct Field(pub u8, pub u8, pub u8);
impl Field {
    pub(crate) const NONE: Self = Self(0, 0, 0);
    fn optional(reg: u8, mask: u8, value: Option<u8>) -> Self {
        value.map_or(Self::NONE, |v| Self(reg, mask, v))
    }
}
