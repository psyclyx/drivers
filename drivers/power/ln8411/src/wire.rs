//! Converter operating points and register decoders.
use crate::regs::{OVPGATE_EN, WPCGATE_EN};
/// Selected input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Wired programmable supply.
    Usb,
    /// Wireless receiver.
    Wireless,
}

impl Source {
    pub(crate) const fn gate(self) -> u8 {
        match self {
            Self::Usb => OVPGATE_EN,
            Self::Wireless => WPCGATE_EN,
        }
    }
    /// Minimum programmable voltage step in microvolts.
    pub const fn step(self) -> u32 {
        match self {
            Self::Usb => 20_000,
            Self::Wireless => 40_000,
        }
    }
}
/// Protection programming sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Revision {
    /// First silicon.
    A1,
    /// Revised undercurrent detection.
    B0,
}

/// Forward charge pump ratio.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ratio {
    /// Two to one.
    Two,
    /// Four to one.
    Four,
}

impl Ratio {
    /// Number of nominal battery volts per input volt, expressed as the reciprocal.
    pub const fn factor(self) -> u32 {
        match self {
            Self::Two => 2,
            Self::Four => 4,
        }
    }
    /// Overvoltage trip point of the selected input in microvolts.
    pub const fn ovp_uv(self) -> u32 {
        match self {
            Self::Two => 12_000_000,
            Self::Four => 22_000_000,
        }
    }
    /// Overcurrent trip point of the selected input in microamps.
    pub const fn ocp_ua(self) -> u32 {
        match self {
            Self::Two => 3_500_000,
            Self::Four => 2_300_000,
        }
    }
}
/// Enabled path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Direct charge.
    Forward(Source, Ratio),
    /// Wireless one-to-two boost.
    Reverse,
}

impl Mode {
    /// CTRL4 mode field.
    pub const fn code(self) -> u8 {
        match self {
            Self::Forward(_, Ratio::Two) => 1,
            Self::Forward(_, Ratio::Four) => 0,
            Self::Reverse => 5,
        }
    }
    /// Expected SYS_STS while switching.
    pub const fn active(self) -> u8 {
        if self.code() == 0 { 0xe0 } else { 0xc8 }
    }
}
/// Encode a battery overvoltage trip point without rounding.
pub const fn ovp(uv: u32) -> Option<u8> {
    if uv >= 4_450_000 && uv <= 5_225_000 && (uv - 4_450_000).is_multiple_of(25_000) {
        Some(((uv - 4_450_000) / 25_000) as u8)
    } else {
        None
    }
}
/// Encode a battery overcurrent trip point without rounding.
pub const fn ocp(ua: u32) -> Option<u8> {
    if ua >= 10_000_000 && ua <= 17_500_000 && (ua - 10_000_000).is_multiple_of(500_000) {
        Some(((ua - 10_000_000) / 500_000) as u8)
    } else {
        None
    }
}
/// Additional channels beyond IBUS, VBUS, VOUT, VBAT and die temperature.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Adc {
    /// Wired input.
    pub usb: bool,
    /// Wireless input.
    pub wireless: bool,
    /// Battery current.
    pub battery_current: bool,
    /// External temperature sense.
    pub thermistor: bool,
}

impl Adc {
    /// ADC_FN_DISABLE1, active low.
    pub const fn disable(self) -> u8 {
        (!self.usb as u8) << 6
            | (!self.wireless as u8) << 5
            | (!self.battery_current as u8) << 2
            | (!self.thermistor as u8) << 1
    }
}
/// Simultaneous readings from the frozen register bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Input current in microamps.
    pub ibus_ua: u32,
    /// Bus voltage in microvolts.
    pub vbus_uv: u32,
    /// Wired input in microvolts.
    pub vusb_uv: Option<u32>,
    /// Wireless input in microvolts.
    pub vwpc_uv: Option<u32>,
    /// Output in microvolts.
    pub vout_uv: u32,
    /// Battery voltage in microvolts.
    pub vbat_uv: u32,
    /// Battery current in microamps.
    pub ibat_ua: Option<u32>,
    /// Raw thermistor channel.
    pub thermistor: Option<u16>,
    /// Die temperature in tenths of a degree Celsius.
    pub die_decic: u32,
}

impl Sample {
    /// Decode the LN8411 driver's high-byte-first channel array, starting at 0x16.
    pub fn decode(bytes: &[u8; 18], enabled: Adc) -> Self {
        let raw = |i: usize| u16::from_be_bytes([bytes[i * 2], bytes[i * 2 + 1]]);
        let val = |i| u32::from(raw(i));
        Self {
            ibus_ua: val(0) * 1563,
            vbus_uv: val(1) * 6250,
            vusb_uv: enabled.usb.then_some(val(2) * 6250),
            vwpc_uv: enabled.wireless.then_some(val(3) * 6250),
            vout_uv: val(4) * 1250,
            vbat_uv: val(5) * 1250,
            ibat_ua: enabled.battery_current.then_some(val(6) * 6250),
            thermistor: enabled.thermistor.then_some(raw(7)),
            die_decic: val(8) * 5,
        }
    }
}
/// Live state with the adjacent four-byte protection bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// SYS_STS.
    pub system: u8,
    /// INT_STAT.
    pub inserted: u8,
    /// Temperature and reverse current.
    pub safety: u8,
    /// Watchdog and voltage fault.
    pub fault1: u8,
    /// Input window.
    pub fault2: u8,
    /// Current, shorts and battery.
    pub fault3: u8,
}

impl Status {
    /// Is this source detected?
    pub const fn present(self, s: Source) -> bool {
        self.inserted & (s.gate() >> 3) != 0
    }
    /// Fatal faults in register order, SAFETY_STS first. Ignore inactive input
    /// undervoltage, standby hints and advisory alarms.
    pub const fn faults(self) -> u32 {
        u32::from_le_bytes([
            self.safety & 0xcb,
            self.fault1 & 0xfc,
            self.fault2 & 0x1a,
            self.fault3 & 0xe3,
        ])
    }
}
/// Read-to-clear IRQ flags and comparator status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Events {
    /// Connection transitions.
    pub insertion: u8,
    /// Temperature, watchdog, converter or bus fault.
    pub fault: u8,
    /// Sync, current and voltage events.
    pub comparator: u8,
    /// Alarm levels.
    pub alarm: u8,
    /// Conversion complete, mode and midpoint flags.
    pub mode: u8,
}

impl Events {
    /// Bus current crossed the UCP falling threshold.
    pub const fn under_current(self) -> bool {
        self.comparator & 0x20 != 0
    }
    /// Conversion just completed.
    pub const fn converted(self) -> bool {
        self.mode & crate::regs::ADC_DONE != 0
    }
}
