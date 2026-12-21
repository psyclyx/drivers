//! TI SNVSA52E sections 8.4.5, 8.5.1 and 8.6. Output currents use
//! nominal transfer functions in µA. All timing values are in ms.
use crate::{Error, Invalid, Result, Unsupported};

/// Driver mode and output enables.
pub const ENABLE: u8 = 0x01;
/// Battery voltage monitoring.
pub const IVFM: u8 = 0x02;
/// LED1 and LED2 flash brightness.
pub const FLASH: [u8; 2] = [0x03, 0x04];
/// LED1 and LED2 torch brightness.
pub const TORCH: [u8; 2] = [0x05, 0x06];
/// Boost converter.
pub const BOOST: u8 = 0x07;
/// Torch ramp and flash duration.
pub const TIMING: u8 = 0x08;
/// Thermistor detection and TORCH pin configuration.
pub const TEMP: u8 = 0x09;
/// Read-to-clear status registers.
pub const FLAGS: [u8; 2] = [0x0a, 0x0b];
/// Product and revision.
pub const ID: u8 = 0x0c;
/// Current scale from the most recent battery voltage intervention.
pub const LAST_FLASH: u8 = 0x0d;

/// TORCH/TEMP pin input.
pub const PIN_EN: u8 = 0x10;
/// External STROBE pin.
pub const STROBE_EN: u8 = 0x20;
/// Strobe reacts to the rising edge.
pub const EDGE: u8 = 0x40;
/// PA synchronization pin.
pub const TX_EN: u8 = 0x80;
/// Software torch.
pub const TORCH_MODE: u8 = 0x08;
/// Software flash.
pub const FLASH_MODE: u8 = 0x0c;

/// Detected device type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// LM3644.
    Base,
    /// LM3644TT, with increased torch current and timeout period.
    Tt,
}
impl Variant {
    /// Validate the device and revision bits. ID bits 7..6 are reserved.
    pub const fn detect(raw: u8) -> core::result::Result<Self, Unsupported> {
        match raw & 0x3f {
            2 => Ok(Self::Base),
            4 => Ok(Self::Tt),
            _ => Err(Unsupported::Identity(raw)),
        }
    }

    /// Flash timeout selected by the low nibble of TIMING.
    #[inline]
    #[must_use]
    pub const fn timeout_ms(self, raw: u8) -> u16 {
        let n = (raw & 0x0f) as u16;
        let base = if n < 10 {
            (n + 1) * 10
        } else {
            100 + (n - 9) * 50
        };
        match self {
            Self::Base => base,
            Self::Tt => base * 4,
        }
    }
    /// Require an exact hardware watchdog setting.
    #[inline]
    #[must_use]
    pub const fn timeout_code(self, ms: u16) -> Option<u8> {
        let scale = match self {
            Self::Base => 1,
            Self::Tt => 4,
        };
        let base = ms / scale;
        if base < 10 || base > 400 {
            return None;
        }
        let raw = if base <= 100 {
            base / 10 - 1
        } else {
            (base - 100) / 50 + 9
        } as u8;
        if self.timeout_ms(raw) == ms {
            Some(raw)
        } else {
            None
        }
    }

    const fn current(self, torch: bool) -> (u32, u32, u32) {
        match (self, torch) {
            (_, false) => (10_900, 11_725, 1_500_000),
            (Self::Base, true) => (977, 1400, 179_000),
            (Self::Tt, true) => (1954, 2800, 360_000),
        }
    }
    /// Nominal LED current with the channel enabled.
    #[inline]
    #[must_use]
    pub const fn current_ua(self, torch: bool, raw: u8) -> u32 {
        let (base, step, _) = self.current(torch);
        base + (raw & 0x7f) as u32 * step
    }
    /// Largest code whose nominal current does not exceed the request.
    /// Zero is handled by the output enable bits.
    #[inline]
    #[must_use]
    pub const fn current_code(self, torch: bool, ua: u32) -> Option<u8> {
        let (base, step, max) = self.current(torch);
        if ua < base || ua > max {
            return None;
        }
        let n = (ua - base) / step;
        Some(if n > 127 { 127 } else { n as u8 })
    }
}

/// Per-output and aggregate current limits from the caller. A zero
/// limit disables the corresponding use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Budget {
    /// Maximum requested LED1 and LED2 currents in µA.
    pub channel_ua: [u32; 2],
    /// Maximum sum of both requested currents in µA.
    pub total_ua: u32,
}

/// Electrical and thermal limits of an installation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Flash current limits.
    pub flash: Budget,
    /// Continuous and TX fallback current limits.
    pub torch: Budget,
    /// Longest permitted flash duration, including external strobes.
    pub timeout_ms: u16,
}

/// TORCH ramp setting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Ramp {
    /// No ramp.
    Immediate,
    /// 1 ms.
    Ms1,
    /// 32 ms.
    Ms32,
    /// 64 ms.
    Ms64,
    /// 128 ms.
    Ms128,
    /// 256 ms.
    Ms256,
    /// 512 ms.
    Ms512,
    /// 1024 ms.
    Ms1024,
}

/// Battery-voltage response during a flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Monitor {
    /// No current adaptation.
    Disabled,
    /// Halt the current increase on a trip.
    Hold,
    /// Reduce current after a trip.
    Down,
    /// Allow recovery as the input rises.
    Track,
}

/// Input voltage monitoring configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Input {
    /// IVFM response.
    pub monitor: Monitor,
    /// 2900 through 3600 mV in 100 mV steps.
    pub threshold_mv: u16,
    /// Apply 50 mV hysteresis.
    pub hysteresis: bool,
    /// Enable undervoltage lockout.
    pub uvlo: bool,
}
impl Input {
    /// Validate and pack IVFM.
    pub fn encode(self) -> core::result::Result<u8, Invalid> {
        let code = threshold(self.threshold_mv, 2900)?;
        Ok((u8::from(self.uvlo) << 6)
            | (code << 3)
            | (u8::from(self.hysteresis) << 2)
            | self.monitor as u8)
    }
}
fn threshold(mv: u16, base: u16) -> core::result::Result<u8, Invalid> {
    if !(base..=base + 700).contains(&mv) || !(mv - base).is_multiple_of(100) {
        return Err(Invalid::Threshold(mv));
    }
    Ok(((mv - base) / 100) as u8)
}

/// Function of the dual-purpose TORCH/TEMP input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TempPin {
    /// External torch command.
    Torch {
        /// Select an active-low trigger.
        active_low: bool,
    },
    /// Temperature monitor with open and short detection.
    Thermistor {
        /// 200 through 900 mV in 100 mV steps.
        threshold_mv: u16,
    },
}
impl TempPin {
    /// Validate and pack TEMP.
    pub fn encode(self) -> core::result::Result<u8, Invalid> {
        match self {
            Self::Torch { active_low } => Ok(0x08 | (u8::from(active_low) << 6)),
            Self::Thermistor { threshold_mv } => Ok(0x31 | (threshold(threshold_mv, 200)? << 1)),
        }
    }
}

/// Static parameters programmed exclusively in standby.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Settings {
    /// Input voltage policy.
    pub input: Input,
    /// Torch or temperature sensing.
    pub pin: TempPin,
    /// Torch ramp.
    pub ramp: Ramp,
    /// Enable 4 MHz instead of 2 MHz.
    pub fast_boost: bool,
    /// Choose 1.9 A instead of 2.8 A boost current limit.
    pub low_limit: bool,
    /// Optional fallback torch current in µA for a TX assertion during
    /// flash. Only the requested LED channels are considered.
    pub tx_ua: Option<[u32; 2]>,
}
impl Default for Settings {
    fn default() -> Self {
        Self {
            input: Input {
                monitor: Monitor::Hold,
                threshold_mv: 2900,
                hysteresis: false,
                uvlo: false,
            },
            pin: TempPin::Torch { active_low: false },
            ramp: Ramp::Ms1,
            fast_boost: false,
            low_limit: false,
            tx_ua: None,
        }
    }
}
impl Settings {
    /// Static fields in setup order. Keep LED short detection enabled.
    pub fn fields(self) -> core::result::Result<[(u8, u8, u8); 3], Invalid> {
        let boost = 0x08 | (u8::from(self.fast_boost) << 1) | u8::from(!self.low_limit);
        Ok([
            (IVFM, 0x7f, self.input.encode()?),
            (BOOST, 0x8f, boost),
            (TEMP, 0x7f, self.pin.encode()?),
        ])
    }
}

/// Source of a flash pulse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Strobe {
    /// Start with the ENABLE write.
    Software,
    /// Externally driven high level.
    Level,
    /// Rising edge starts the hardware-timed pulse.
    Edge,
}

/// Requested output. Use zero to disable a channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// Continuous output.
    Torch {
        /// Requested LED currents, in µA.
        ua: [u32; 2],
        /// Arm TORCH input instead of lighting immediately.
        external: bool,
    },
    /// Hardware-timed pulse.
    Flash {
        /// Requested LED currents, in µA.
        ua: [u32; 2],
        /// Exact watchdog duration.
        timeout_ms: u16,
        /// Software or hardware trigger.
        strobe: Strobe,
    },
}

/// Complete checked register image. The controller constructs it from
/// the original request so external code cannot bypass validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// Final enable register after setting all static and brightness fields.
    pub enable: u8,
    /// Flash brightness with independent currents.
    pub flash: [u8; 2],
    /// Torch brightness, also used for TX fallback.
    pub torch: [u8; 2],
    /// Ramp and hardware timeout.
    pub timing: u8,
    /// Actual nominal primary currents in µA after rounding.
    pub nominal_ua: [u32; 2],
}

#[derive(Default)]
struct Levels {
    code: [u8; 2],
    nominal: [u32; 2],
    mask: u8,
}
fn levels(v: Variant, torch: bool, ua: [u32; 2], budget: Budget) -> Result<Levels> {
    let mut out = Levels::default();
    for (i, &value) in ua.iter().enumerate() {
        if value == 0 {
            continue;
        }
        let bad = Invalid::Current {
            led: i as u8 + 1,
            ua: value,
        };
        if value > budget.channel_ua[i] {
            return Err(bad.into());
        }
        let code = v.current_code(torch, value).ok_or(bad)?;
        out.code[i] = code;
        out.nominal[i] = v.current_ua(torch, code);
        out.mask |= 1 << i;
    }
    if out.mask == 0 {
        return Err(Invalid::Dark.into());
    }
    if ua[0]
        .checked_add(ua[1])
        .is_none_or(|sum| sum > budget.total_ua)
    {
        return Err(Invalid::Total.into());
    }
    Ok(out)
}
impl Plan {
    /// Pure request validation. Brightness rounds down and duration
    /// must be exact. LED2 override bits in LED1 registers are cleared.
    #[inline]
    pub fn new(v: Variant, s: Settings, limits: Limits, request: Request) -> Result<Self> {
        s.fields()?;
        let temp = matches!(s.pin, TempPin::Thermistor { .. });
        let timing = (s.ramp as u8) << 4;
        match request {
            Request::Torch { ua, external } => {
                if external && temp {
                    return Err(Unsupported::Thermistor.into());
                }
                let l = levels(v, true, ua, limits.torch)?;
                let enable = l.mask
                    | if external { 0 } else { TORCH_MODE }
                    | if temp || external { PIN_EN } else { 0 };
                Ok(Self {
                    enable,
                    flash: [0; 2],
                    torch: l.code,
                    timing,
                    nominal_ua: l.nominal,
                })
            }
            Request::Flash {
                ua,
                timeout_ms,
                strobe,
            } => {
                let code = v
                    .timeout_code(timeout_ms)
                    .filter(|_| timeout_ms <= limits.timeout_ms)
                    .ok_or(Invalid::Duration(timeout_ms))?;
                let l = levels(v, false, ua, limits.flash)?;
                let mut enable = l.mask
                    | match strobe {
                        Strobe::Software => FLASH_MODE,
                        Strobe::Level => STROBE_EN,
                        Strobe::Edge => STROBE_EN | EDGE,
                    };
                if temp {
                    enable |= PIN_EN;
                }
                let mut torch = [0; 2];
                if let Some(mut fallback) = s.tx_ua {
                    for (i, value) in fallback.iter_mut().enumerate() {
                        if ua[i] == 0 {
                            *value = 0;
                        } else if *value == 0 || *value > l.nominal[i] {
                            return Err(Error::Invalid(Invalid::Fallback(i as u8 + 1)));
                        }
                    }
                    torch = levels(v, true, fallback, limits.torch)?.code;
                    enable |= TX_EN;
                }
                Ok(Self {
                    enable,
                    flash: l.code,
                    torch,
                    timing: timing | code,
                    nominal_ua: l.nominal,
                })
            }
        }
    }

    /// Register order prior to the final ENABLE write.
    #[inline]
    #[must_use]
    pub const fn fields(self) -> [(u8, u8, u8); 5] {
        [
            (FLASH[0], 0xff, self.flash[0]),
            (FLASH[1], 0x7f, self.flash[1]),
            (TORCH[0], 0xff, self.torch[0]),
            (TORCH[1], 0x7f, self.torch[1]),
            (TIMING, 0x7f, self.timing),
        ]
    }
}

hw::flags! {
    /// FLAGS1 in bits 0..7 and FLAGS2 in bits 8..12.
    pub struct Flags(u16){
        /// The pulse reached its hardware timeout.
        TIMEOUT=0,"FLASH_TIMEOUT";
        /// Undervoltage lockout.
        UVLO=1,"UVLO";
        /// Die temperature shutdown.
        THERMAL=2,"TSD";
        /// Current limiting occurred.
        CURRENT=3,"CURRENT_LIMIT";
        /// LED2 short.
        LED2_SHORT=4,"VLED2_SHORT";
        /// LED1 short.
        LED1_SHORT=5,"VLED1_SHORT";
        /// Shorted boost output.
        OUTPUT_SHORT=6,"VOUT_SHORT";
        /// TX assertion.
        TX=7,"TX";
        /// Thermistor threshold crossed.
        TEMP=8,"TEMP_TRIP";
        /// Boost overvoltage.
        OVERVOLTAGE=9,"OVP";
        /// Input voltage monitor intervention.
        IVFM=10,"IVFM_TRIP";
        /// Thermistor open circuit.
        NTC_OPEN=11,"NTC_OPEN";
        /// Thermistor short.
        NTC_SHORT=12,"NTC_SHORT";
    }
}
impl Flags {
    /// Convert both status registers, discarding reserved bits.
    #[must_use]
    pub const fn decode(first: u8, second: u8) -> Self {
        Self(u16::from_le_bytes([first, second & 0x1f]))
    }
    /// Conditions requiring standby. Current limiting alone is included
    /// conservatively even though hardware can continue operating.
    #[must_use]
    pub const fn faults(self) -> Self {
        self.without(Self::TIMEOUT.with(Self::TX).with(Self::IVFM))
    }
}
