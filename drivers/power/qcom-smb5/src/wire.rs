//! Physical settings for the PM8150B and PM7250B parameter table.
//! linux: qpnp-smb5.c, smb5_pm8150b_params.
use crate::{Charger, Error, Invalid, Result};

/// Present charging phase, BATTERY_CHARGER_STATUS_1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Phase {
    /// Charging inhibited.
    Inhibit,
    /// Very low battery.
    Trickle,
    /// Pre-charge.
    Precharge,
    /// Full current.
    Fast,
    /// Constant voltage.
    Taper,
    /// Terminated.
    Terminated,
    /// Temporarily paused.
    Paused,
    /// Disabled.
    Disabled,
}

impl Phase {
    /// Decode the three-bit charging state.
    pub const fn decode(status: u8) -> Self {
        match status & 7 {
            0 => Self::Inhibit,
            1 => Self::Trickle,
            2 => Self::Precharge,
            3 => Self::Fast,
            4 => Self::Taper,
            5 => Self::Terminated,
            6 => Self::Paused,
            _ => Self::Disabled,
        }
    }
}
/// Result of automatic power source detection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Adapter {
    /// Conversion pending.
    Pending,
    /// Standard BC1.2 port.
    Bc(Charger),
    /// OCP.
    Other,
    /// No stable data termination.
    Floating,
    /// High-voltage dedicated charger.
    Qc2,
    /// Adjustable high-voltage dedicated charger.
    Qc3,
    /// Unrecognized combination.
    Unknown,
}

impl Adapter {
    /// linux: smblib_get_apsd_result.
    pub const fn decode(status: u8, result: u8) -> Self {
        if status & 1 == 0 {
            return Self::Pending;
        }
        match result & 0x7f {
            1 => Self::Bc(Charger::Sdp),
            2 => Self::Other,
            4 => Self::Bc(Charger::Cdp),
            8 => Self::Bc(Charger::Dcp),
            16 => Self::Floating,
            0x28 => Self::Qc2,
            0x48 => Self::Qc3,
            _ => Self::Unknown,
        }
    }
}
/// Converter switching frequency, in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Frequency {
    /// 600 kHz.
    Khz600,
    /// 800 kHz.
    Khz800,
    /// 1050 kHz.
    Khz1050,
    /// 1200 kHz.
    Khz1200,
}

impl Frequency {
    /// DCDC_FSW_SEL, using the doubled buck frequency table.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Khz600 => 15,
            Self::Khz800 => 11,
            Self::Khz1050 => 8,
            Self::Khz1200 => 7,
        }
    }
}
/// Fast-charge safety timeout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Safety {
    /// 192 minutes.
    Min192,
    /// 384 minutes.
    Min384,
    /// 768 minutes.
    Min768,
    /// 1536 minutes.
    Min1536,
}

/// Recharge trigger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recharge {
    /// VBAT in millivolts.
    Voltage(u16),
    /// Gauge SOC percentage.
    Percent(u8),
}

impl Recharge {
    /// ADC threshold with a 194.637 µV LSB or an 8-bit SOC code.
    /// linux: smb5_configure_recharging, smblib_set_prop_rechg_soc_thresh.
    pub const fn code(self) -> Result<u16> {
        match self {
            Self::Voltage(mv) if mv != 0 && mv <= 4790 => {
                Ok((mv as u64 * 1_000_000 / 194_637) as u16)
            }
            Self::Percent(soc) if soc <= 100 => Ok((soc as u16 * 255 + 50) / 100),
            _ => Err(Error::Invalid(Invalid::Range)),
        }
    }
}
/// Signed termination thresholds in milliamps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Termination {
    /// Upper threshold.
    pub high_ma: i16,
    /// Lower threshold.
    pub low_ma: i16,
}

impl Termination {
    /// Big-endian ADC upper and lower limits. linux: RAW_ITERM.
    pub fn bytes(self) -> Result<[u8; 4]> {
        if self.low_ma > self.high_ma || self.low_ma < -10000 || self.high_ma > 10000 {
            return Err(Error::Invalid(Invalid::Range));
        }
        let code = |ma: i16| ((i32::from(ma) * 32767 / 10000) as i16).to_be_bytes();
        let [a, b] = code(self.high_ma);
        let [c, d] = code(self.low_ma);
        Ok([a, b, c, d])
    }
}
/// Maximum authorized values at this controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cap {
    /// Pack float voltage.
    pub float_mv: u16,
    /// Fast charge current.
    pub charge_ma: u16,
    /// USB input current.
    pub usb_ma: u16,
    /// Auxiliary input current, zero for unused.
    pub dc_ma: u16,
    /// OTG output current, zero for unused.
    pub otg_ma: u16,
}

impl Cap {
    /// Check the limits against the hardware ranges. Individual settings
    /// must be exactly representable. Limits need not be step aligned.
    pub const fn valid(self) -> bool {
        self.float_mv >= 3600
            && self.float_mv <= 4790
            && self.charge_ma <= 8000
            && self.usb_ma <= 5000
            && self.dc_ma <= 1500
            && self.otg_ma <= 3000
    }
}
/// One validated charge configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Charge {
    /// Battery regulation voltage.
    pub float_mv: u16,
    /// Maximum fast charge current.
    pub current_ma: u16,
    /// Safety timer.
    pub safety: Safety,
    /// ADC termination thresholds, or retain firmware settings.
    pub termination: Option<Termination>,
    /// Recharge point.
    pub recharge: Recharge,
    /// Inhibit band below float, 50, 100, 200 or 300 mV.
    pub inhibit_mv: Option<u16>,
}

/// Exact hardware units. Reject rounding or overflows before any writes.
pub const fn encode(value: u16, min: u16, max: u16, step: u16) -> Result<u8> {
    if value < min || value > max {
        return Err(Error::Invalid(Invalid::Limit));
    }
    if step == 0 || !(value - min).is_multiple_of(step) || (value - min) / step > 255 {
        return Err(Error::Invalid(Invalid::Step));
    }
    Ok(((value - min) / step) as u8)
}
impl Charge {
    /// Validate the complete profile and return FCC and FV codes.
    pub fn codes(self, cap: Cap) -> Result<(u8, u8)> {
        if !cap.valid() || self.current_ma == 0 {
            return Err(Error::Invalid(Invalid::Limit));
        }
        let fcc = encode(self.current_ma, 0, cap.charge_ma, 50)?;
        let fv = encode(self.float_mv, 3600, cap.float_mv, 10)?;
        if let Some(t) = self.termination {
            t.bytes()?;
        }
        self.recharge.code()?;
        if matches!(self.recharge,Recharge::Voltage(v) if v>=self.float_mv) {
            return Err(Error::Invalid(Invalid::Range));
        }
        self.inhibit()?;
        Ok((fcc, fv))
    }
    /// Analog inhibit selector.
    pub const fn inhibit(self) -> Result<Option<u8>> {
        match self.inhibit_mv {
            None => Ok(None),
            Some(50) => Ok(Some(0)),
            Some(100) => Ok(Some(1)),
            Some(200) => Ok(Some(2)),
            Some(300) => Ok(Some(3)),
            _ => Err(Error::Invalid(Invalid::Step)),
        }
    }
}
/// Watchdog thresholds with the eight-second shutdown stage enabled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Watchdog {
    /// First notification, 62,500 to 8,000,000 µs, powers of two.
    pub snarl_us: u32,
    /// Second notification, 16 to 128 s, powers of two.
    pub bark_s: u16,
}

impl Watchdog {
    /// linux: smb5_init_hw, SNARL_BARK_BITE_WD_CFG.
    pub const fn bits(self) -> Result<u8> {
        let snarl = self.snarl_us / 62500;
        let bark = self.bark_s / 16;
        if !snarl.is_power_of_two()
            || snarl > 128
            || !self.snarl_us.is_multiple_of(62500)
            || !bark.is_power_of_two()
            || bark > 8
            || !self.bark_s.is_multiple_of(16)
        {
            return Err(Error::Invalid(Invalid::Range));
        }
        Ok(0x83 | (snarl.trailing_zeros() as u8) << 4 | (bark.trailing_zeros() as u8) << 2)
    }
}
