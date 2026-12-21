//! IPC interrupt words. Linux `link_device_memory.h` MASK_* and CMD_*.
use crate::{Error, Result};
const VALID: u16 = 0x80;
const COMMAND: u16 = 0x40;
const FIELD: u16 = 0x3f;

hw::flags! {
    /// Data-path interrupt mask bits. Multiple rings may be signalled together.
    pub struct Flags(u8){
        /// Raw queue notification, also used for uplink packet processing.
        SEND_RAW=0,"MASK_SEND_RAW";
        /// Formatted queue notification.
        SEND_FMT=1,"MASK_SEND_FMT";
        /// Raw space available.
        RES_ACK_RAW=2,"MASK_RES_ACK_RAW";
        /// Formatted space available.
        RES_ACK_FMT=3,"MASK_RES_ACK_FMT";
        /// Request raw space notification.
        REQ_ACK_RAW=4,"MASK_REQ_ACK_RAW";
        /// Request formatted space notification.
        REQ_ACK_FMT=5,"MASK_REQ_ACK_FMT";
    }
}
/// Control-plane command, excluding the two validity bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Command {
    /// Prepare IPC structures.
    InitStart = 1,
    /// Host clients are ready.
    InitEnd = 2,
    /// Query active peer.
    RequestActive = 3,
    /// Active response.
    Active = 4,
    /// Synchronize host time.
    RequestTime = 5,
    /// AP panic notice.
    Panic = 6,
    /// CP reset.
    CrashReset = 7,
    /// CP entered IPC.
    PhoneStart = 8,
    /// CP fatal exit.
    CrashExit = 9,
    /// CP deep sleep.
    DeepSleep = 10,
    /// Nonvolatile storage rebuild.
    Rebuild = 11,
    /// Emergency shutdown.
    EmergencyDown = 12,
    /// Host structures ready.
    InitDone = 13,
    /// Silent nonvolatile storage rebuild.
    SilentRebuild = 14,
    /// Normal shutdown.
    PowerOff = 15,
}
impl TryFrom<u8> for Command {
    type Error = Error;
    fn try_from(code: u8) -> Result<Self> {
        match code {
            1 => Ok(Self::InitStart),
            2 => Ok(Self::InitEnd),
            3 => Ok(Self::RequestActive),
            4 => Ok(Self::Active),
            5 => Ok(Self::RequestTime),
            6 => Ok(Self::Panic),
            7 => Ok(Self::CrashReset),
            8 => Ok(Self::PhoneStart),
            9 => Ok(Self::CrashExit),
            10 => Ok(Self::DeepSleep),
            11 => Ok(Self::Rebuild),
            12 => Ok(Self::EmergencyDown),
            13 => Ok(Self::InitDone),
            14 => Ok(Self::SilentRebuild),
            15 => Ok(Self::PowerOff),
            _ => Err(Error::Field),
        }
    }
}
/// Exactly one command or a set of data notifications.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interrupt {
    /// Commands are mutually exclusive.
    Command(Command),
    /// Data and flow-control bits.
    Data(Flags),
}
impl Interrupt {
    /// Extract the low-byte indication. The upper byte belongs to
    /// transport-specific metadata and is ignored.
    pub fn decode(word: u16) -> Result<Self> {
        if word & VALID == 0 {
            return Err(Error::Field);
        }
        let value = (word & FIELD) as u8;
        if word & COMMAND != 0 {
            Ok(Self::Command(value.try_into()?))
        } else {
            Ok(Self::Data(Flags(value)))
        }
    }
    /// Set the validity bit and select exactly one indication format.
    pub const fn encode(self) -> u16 {
        match self {
            Self::Command(cmd) => VALID | COMMAND | cmd as u16,
            Self::Data(flags) => VALID | (flags.0 as u16 & FIELD),
        }
    }
}
