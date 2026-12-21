//! Wireless power units, capabilities and event decoding.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    regs::{
        CC_RECEIVED, CC_SENT, PP_RECEIVED, PROTECTION, RX_CONNECTED, TX_CONFLICT, TX_PING_OCP,
        VOUT_ON,
    },
};
/// Low four bits of SYSTEM_MODE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// No AC detected.
    Idle,
    /// Baseline power.
    Basic,
    /// Extended power.
    Extended,
    /// High power.
    Proprietary,
    /// Reverse power.
    Transmit,
    /// Transmitter stopped on a foreign object.
    ForeignObject,
}

impl Mode {
    /// Decode the mode, ignoring unrelated high bits.
    pub fn decode(raw: u8) -> Result<Self> {
        match raw & 15 {
            0 => Ok(Self::Idle),
            1 => Ok(Self::Basic),
            2 => Ok(Self::Extended),
            3 => Ok(Self::Proprietary),
            8 => Ok(Self::Transmit),
            9 => Ok(Self::ForeignObject),
            v => Err(Error::Unsupported(Unsupported::Mode(v))),
        }
    }
    /// Can receive power from a transmitter.
    pub const fn receiving(self) -> bool {
        matches!(self, Self::Basic | Self::Extended | Self::Proprietary)
    }
    /// OVSET code and exclusive voltage ceiling in millivolts.
    pub const fn protection(self) -> Option<(u8, u16)> {
        match self {
            Self::Basic => Some((4, 13_000)),
            Self::Extended => Some((2, 16_700)),
            Self::Proprietary => Some((6, 24_700)),
            _ => None,
        }
    }
}
/// Communication capacitor switches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Capacitors {
    /// Disconnect.
    Off = 0,
    /// COM1 and COM2.
    OneTwo = 0xc0,
    /// COMA and COMB.
    Ab = 0x30,
    /// COM1 and COMB.
    OneB = 0x60,
    /// All switches.
    All = 0xf0,
}

/// End of power transfer code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reason {
    /// Unspecified.
    Unknown = 0,
    /// End of charge.
    Full = 1,
    /// Internal fault.
    Internal = 2,
    /// Overtemperature.
    Temperature = 3,
    /// Overvoltage.
    Voltage = 4,
    /// Overcurrent.
    Current = 5,
    /// Battery failure.
    Battery = 6,
    /// Reconfigure.
    Reconfigure = 7,
    /// Transmitter did not respond.
    NoResponse = 8,
    /// Power negotiation failed.
    Negotiation = 10,
    /// Restart request.
    Restart = 11,
    /// Request fallback to BPP.
    Baseline = 0xf3,
}

/// Silicon and firmware versions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Hardware revision.
    pub revision: u8,
    /// OTP major and minor.
    pub otp: (u16, u16),
    /// SRAM major and minor.
    pub sram: (u16, u16),
}

impl Detected {
    /// The low four calibration bits must be clear. Firmware 0x22 also
    /// requires the EPP calibrated flag.
    pub const fn calibrated(self, mode: Mode, status: u16, cal: u8) -> bool {
        if !mode.receiving() || status & VOUT_ON == 0 {
            return false;
        }
        if matches!(mode, Mode::Basic) {
            return true;
        }
        if self.otp.1 < 0x22 {
            cal.trailing_zeros() >= 4
        } else {
            cal & 0x2f == 0x20
        }
    }
}
/// Receiver view of the active transmitter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// Power transmitter manufacturer code.
    pub manufacturer: u16,
    /// Proprietary identifier.
    pub id: u32,
    /// WPC revision byte.
    pub revision: u8,
    /// Transmitter capabilities.
    pub flags: u8,
    /// Guaranteed power in milliwatts.
    pub guaranteed_mw: u32,
    /// Potential power in milliwatts.
    pub potential_mw: u32,
    /// Negotiated power in milliwatts.
    pub negotiated_mw: u32,
}

/// Live measurement registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Current operating mode.
    pub mode: Mode,
    /// STATUS flags.
    pub status: u16,
    /// Rectified voltage in millivolts.
    pub rectified_mv: u16,
    /// Output voltage in millivolts.
    pub output_mv: u16,
    /// Output current in milliamps.
    pub output_ma: u16,
    /// Die temperature in degrees Celsius.
    pub die_c: i16,
    /// Operating frequency in kHz.
    pub frequency_khz: u16,
    /// Ping frequency in kHz.
    pub ping_khz: u16,
    /// Effective duty in percent.
    pub duty_percent: u8,
    /// Bridge control.
    pub bridge: u8,
    /// Transmitted milliwatts.
    pub transmitted_mw: u16,
    /// Received milliwatts.
    pub received_mw: u16,
}

/// Interrupt snapshot with mode-dependent bit aliases.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Events {
    /// Interrupt flags.
    pub bits: u16,
    /// Decode for the transmit role.
    pub transmitting: bool,
}

impl Events {
    /// Active protection and transmitter conflict events.
    pub const fn faults(self) -> u16 {
        self.bits
            & if self.transmitting {
                PROTECTION | TX_CONFLICT | TX_PING_OCP
            } else {
                PROTECTION
            }
    }
    /// Inbound channel message waiting.
    pub const fn message(self) -> bool {
        !self.transmitting && self.bits & CC_RECEIVED != 0
    }
    /// Proprietary packet waiting.
    pub const fn packet(self) -> bool {
        self.bits & PP_RECEIVED != 0
    }
    /// Receiver detected in transmit mode.
    pub const fn connected(self) -> bool {
        self.transmitting && self.bits & RX_CONNECTED != 0
    }
    /// End of bidirectional channel transmission.
    pub const fn sent(self) -> bool {
        self.bits & CC_SENT != 0
    }
}
/// WPC power registers use 0.5 W units.
pub const fn power_mw(raw: u8) -> u32 {
    raw as u32 * 500
}
/// Require an exact, nonzero half-watt multiple.
pub const fn power_code(mw: u32) -> Option<u8> {
    if mw > 0 && mw <= 127_500 && mw.is_multiple_of(500) {
        Some((mw / 500) as u8)
    } else {
        None
    }
}
/// Frequency period field clocked at 60 MHz.
pub const fn period(khz: u16) -> Option<u16> {
    if khz == 0 || khz > 60_000 {
        None
    } else {
        Some(60_000 / khz - 1)
    }
}
/// WPC 1.2.4 §5.2.2.4.1, excluding header and checksum.
pub const fn message_len(h: u8) -> usize {
    match h {
        0..=31 => 1,
        32..=127 => 2 + (h as usize - 32) / 16,
        128..=223 => 8 + (h as usize - 128) / 8,
        _ => 20 + (h as usize - 224) / 4,
    }
}
/// Proprietary power-control packet with a CRC-8 (poly 0x07, seed 0xff).
pub fn charge_packet(percent: u8) -> Result<[u8; 5]> {
    if percent > 100 {
        return Err(Error::Invalid(Invalid::Packet));
    }
    let mut packet = [0x48, 8, 16, percent * 2, 0];
    packet[4] = i2c::smbus::pec(0xff, &packet[1..4]);
    Ok(packet)
}
/// Validate a proprietary charge packet and recover the percentage.
pub fn charge_percent(data: &[u8]) -> Result<u8> {
    let [0x48, 8, 16, value, crc] = data else {
        return Err(Error::Invalid(Invalid::Packet));
    };
    if i2c::smbus::pec(0xff, &data[1..4]) != *crc {
        return Err(Error::Device(Fault::Crc));
    }
    if *value > 200 {
        return Err(Error::Invalid(Invalid::Packet));
    }
    Ok(*value / 2)
}
