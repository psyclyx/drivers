//! Shared structure, registers, events and measurements.
use crate::{Error, Invalid, Result};

/// NU1669_CHIP_ID.
pub const CHIP: u16 = 0x1669;
/// NU1669_HW_VERSION.
pub const HARDWARE: u8 = 0;
/// NU1669_CUSTOMER_ID of the Oplus firmware.
pub const CUSTOMER: u8 = 4;

/// Plain registers, 16-bit addresses.
pub mod reg {
    /// Length of a buffered write. The data follows.
    pub const LENGTH: u16 = 0x0000;
    /// First data byte of a buffered write.
    pub const DATA: u16 = 0x0001;
    /// Structure offset. Writing it starts the transfer.
    pub const OFFSET: u16 = 0x0060;
    /// Standby and bus access control.
    pub const SP_CTRL0: u16 = 0x0090;
    /// Shared structure in SRAM.
    pub const INFO: u16 = 0x2100;
    /// Buffer busy flag inside the structure.
    pub const BUSY: u16 = 0x212c;
}
/// Offsets in the shared structure, `struct chip_info`.
pub mod info {
    /// Chip, hardware, customer and firmware identity.
    pub const IDENTITY: u8 = 0x00;
    /// Firmware version.
    pub const VERSION: u8 = 0x04;
    /// Control error value, protocol, power capability.
    pub const PROFILE: u8 = 0x10;
    /// Transmitter manufacturer.
    pub const MANUFACTURER: u8 = 0x14;
    /// Transmitter command.
    pub const COMMAND: u8 = 0x16;
    /// Firmware check request.
    pub const CHECK: u8 = 0x17;
    /// Magnetic cover present.
    pub const COVER: u8 = 0x18;
    /// Interrupt flags.
    pub const FLAGS: u8 = 0x20;
    /// Interrupt acknowledge.
    pub const CLEAR: u8 = 0x28;
    /// Output voltage setpoint.
    pub const OUTPUT: u8 = 0x30;
    /// Six measurements.
    pub const SAMPLE: u8 = 0x34;
    /// Direct path request.
    pub const DIRECT: u8 = 0x44;
    /// Direct path state.
    pub const DIRECT_STATE: u8 = 0x46;
    /// Communication modulation.
    pub const MODULATION: u8 = 0x4d;
    /// Outgoing packet.
    pub const SEND: u8 = 0x51;
    /// Received packet.
    pub const RECEIVED: u8 = 0x5b;
    /// EPP reference frequency and quality factor.
    pub const REFERENCE: u8 = 0x9e;
    /// Coefficient load command.
    pub const FOD_LOAD: u8 = 0xa0;
    /// Coefficient count.
    pub const FOD_LENGTH: u8 = 0xa1;
    /// Four blocks of ten coefficients.
    pub const FOD: [u8; 4] = [0xa3, 0xad, 0xb7, 0xc1];
}
/// Longest buffered write, WRITE_DATA_LENGTH.
pub const MAX_WRITE: usize = 15;
/// NU1669_FOD_PARM_LEN_MAX.
pub const MAX_FOD: usize = 40;

/// Interrupt flags. Some bits mean different things when transmitting.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Events(pub u32);
impl Events {
    /// Output regulator on.
    pub const LDO_ON: u32 = 1 << 7;
    /// Output regulator off.
    pub const LDO_OFF: u32 = 1 << 8;
    /// EPP capability known.
    pub const CAPABILITY: u32 = 1 << 9;
    /// Packet received from the transmitter.
    pub const RECEIVED: u32 = 1 << 10;
    /// Packet not sent in time.
    pub const SEND_TIMEOUT: u32 = 1 << 11;
    /// Packet sent.
    pub const SENT: u32 = 1 << 12;
    /// Transmitter manufacturer known.
    pub const MANUFACTURER: u32 = 1 << 19;
    /// EPP negotiation failed, when receiving.
    pub const NEGOTIATION: u32 = 1 << 29;
    /// Receiver protections: overcurrent 0, hard overvoltage 2, output
    /// overvoltage 3, temperature 4 and 5, pump voltages 6, 14 and 15,
    /// regulator overpower 17, output short 18, pump undercurrent 20.
    pub const RECEIVER_FAULTS: u32 = 0x0016_c07d;
    /// The rectifier clamp engaged. The vendor driver logs it and goes on
    /// charging, because the clamp is the protection.
    pub const CLAMP: u32 = 1 << 1;
    /// NU1669_TX_ERR_MASK: rectifier overvoltage 1, foreign field 24,
    /// overcurrent 25, overvoltage 26, undervoltage 27, foreign object
    /// 28, temperature 29, control timeout 30, end of power 31.
    pub const TRANSMITTER_FAULTS: u32 = 0xff00_0002;
    /// All bits are set.
    pub const fn has(self, mask: u32) -> bool {
        self.0 & mask == mask
    }
    /// The flag word cannot be trusted. NU1669_ERR_IRQ_VALUE.
    pub const fn unreadable(self) -> bool {
        self.0 == u32::MAX
    }
    /// Protection bits for one direction.
    pub const fn faults(self, transmitting: bool) -> u32 {
        self.0
            & if transmitting {
                Self::TRANSMITTER_FAULTS
            } else {
                Self::RECEIVER_FAULTS
            }
    }
}

/// Protocol in use with the transmitter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Basic Power Profile.
    Basic,
    /// Extended Power Profile.
    Extended,
    /// Not established.
    Unknown(u8),
}
/// Transmitter profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    /// Protocol.
    pub mode: Mode,
    /// Last control error.
    pub control_error: i8,
    /// Reported power capability in mW. Zero means not reported.
    pub capability_mw: u32,
}
impl Profile {
    /// Decode the first three bytes at [`info::PROFILE`].
    pub const fn decode(b: [u8; 3]) -> Self {
        Self {
            mode: match b[1] {
                0x04 => Mode::Basic,
                0x31 => Mode::Extended,
                n => Mode::Unknown(n),
            },
            control_error: b[0].cast_signed(),
            capability_mw: b[2] as u32 * 500,
        }
    }
    /// Power class that the vendor driver uses, in mW: 5, 10, and 11 or
    /// 15 W depending on the board. `nu1669_get_power_cap`.
    pub const fn class_mw(&self, board_11w: bool) -> u32 {
        match self.mode {
            Mode::Basic | Mode::Unknown(_) => 5000,
            Mode::Extended => match self.capability_mw {
                1..10_000 => 5000,
                11_000.. if board_11w => 11_000,
                15_000.. => 15_000,
                _ => 10_000,
            },
        }
    }
}

/// One set of receiver measurements.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Sample {
    /// Output voltage in mV.
    pub output_mv: u16,
    /// Output current in mA.
    pub output_ma: u16,
    /// Rectifier voltage in mV.
    pub rectifier_mv: u16,
    /// Voltage across the output switch.
    pub drop_mv: u16,
    /// Direct path voltage in mV.
    pub direct_mv: u16,
    /// Junction temperature as the firmware reports it.
    pub junction: u16,
}
impl Sample {
    /// Decode the block at [`info::SAMPLE`].
    pub const fn decode(b: [u8; 12]) -> Self {
        const fn at(b: &[u8; 12], i: usize) -> u16 {
            u16::from_le_bytes([b[i], b[i + 1]])
        }
        Self {
            output_mv: at(&b, 0),
            output_ma: at(&b, 2),
            rectifier_mv: at(&b, 4),
            drop_mv: at(&b, 6),
            direct_mv: at(&b, 8),
            junction: at(&b, 10),
        }
    }
}
/// Reason for stopping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trip {
    /// Output voltage above the limit.
    Output,
    /// Rectifier voltage above the limit.
    Rectifier,
    /// Output current above the limit.
    Current,
    /// Junction temperature above the limit.
    Temperature,
    /// Measurement missing, saturated or not readable.
    Reading,
    /// Protection flags raised by the chip.
    Interrupt(u32),
}
/// Board ceilings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Highest output voltage in mV, for setpoints and measurements.
    pub output_mv: u16,
    /// Highest rectifier voltage in mV.
    pub rectifier_mv: u16,
    /// Highest output current in mA.
    pub output_ma: u16,
    /// Highest junction reading. The vendor source prints this value
    /// without a unit.
    pub junction: u16,
}
impl Limits {
    /// Reject ceilings of zero, or saturated ones that could never trip.
    pub fn validate(self) -> Result<Self> {
        let all = [
            self.output_mv,
            self.rectifier_mv,
            self.output_ma,
            self.junction,
        ];
        if all.iter().any(|v| matches!(*v, 0 | u16::MAX)) {
            return Err(Error::Invalid(Invalid::Limits));
        }
        Ok(self)
    }
    /// Compare measurements. With `powered` the output must be present.
    pub const fn check(&self, s: Sample, powered: bool) -> core::result::Result<(), Trip> {
        // All ones is a dead bus.
        if (powered && (s.output_mv == 0 || s.rectifier_mv == 0))
            || s.output_mv == u16::MAX
            || s.output_ma == u16::MAX
            || s.rectifier_mv == u16::MAX
            || s.junction == u16::MAX
        {
            return Err(Trip::Reading);
        }
        if s.output_mv > self.output_mv {
            return Err(Trip::Output);
        }
        if s.rectifier_mv > self.rectifier_mv {
            return Err(Trip::Rectifier);
        }
        if s.output_ma > self.output_ma {
            return Err(Trip::Current);
        }
        if s.junction > self.junction {
            return Err(Trip::Temperature);
        }
        Ok(())
    }
}
/// Coefficient set to replace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FodMode {
    /// Basic Power Profile.
    Basic = 1,
    /// Extended Power Profile.
    Extended = 2,
    /// Vendor fast charging.
    Fast = 3,
}
/// In-band packet to the transmitter. `nu1669_send_msg`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Message {
    /// Ask for a value with a command and its complement.
    Query(u8),
    /// Ask for the transmitter identity.
    Identity(u8),
    /// Command with three parameter bytes.
    Command(u8, [u8; 3]),
    /// Quality factor pair of the coil match.
    Match([u8; 2]),
}
impl Message {
    /// Bytes for the outgoing packet and the count to write.
    pub const fn encode(self) -> ([u8; 5], usize) {
        match self {
            Self::Query(c) => ([0x18, c, !c, 0xff, 0], 5),
            Self::Identity(c) => ([0x18, c, 0, 0, 0], 5),
            Self::Command(c, [x, y, z]) => ([0x48, c, x, y, z], 5),
            Self::Match([f, q]) => ([0x38, 0x48, f, q, 0], 4),
        }
    }
}
