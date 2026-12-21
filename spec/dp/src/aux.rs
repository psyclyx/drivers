//! Native and I²C-over-AUX requests and replies.
//! linux: `include/drm/display/drm_dp.h` DP_AUX_*.
use crate::{Error, Result};

/// Maximum data bytes in a single AUX command.
pub const MAX_PAYLOAD: usize = 16;
/// Last byte in the native address space.
pub const LAST_DPCD: u32 = 0x000f_ffff;
/// Command nibble including the I²C middle-of-transaction flag.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Command {
    /// I²C write followed by STOP.
    Write = 0,
    /// I²C read followed by STOP.
    Read = 1,
    /// Query status of an I²C write.
    Status = 2,
    /// I²C write retaining bus ownership.
    WriteMot = 4,
    /// I²C read retaining bus ownership.
    ReadMot = 5,
    /// Query status retaining bus ownership.
    StatusMot = 6,
    /// Write DPCD.
    NativeWrite = 8,
    /// Read DPCD.
    NativeRead = 9,
}
impl Command {
    /// Decode a command nibble.
    pub const fn parse(raw: u8) -> Result<Self> {
        match raw {
            0 => Ok(Self::Write),
            1 => Ok(Self::Read),
            2 => Ok(Self::Status),
            4 => Ok(Self::WriteMot),
            5 => Ok(Self::ReadMot),
            6 => Ok(Self::StatusMot),
            8 => Ok(Self::NativeWrite),
            9 => Ok(Self::NativeRead),
            _ => Err(Error::Command(raw)),
        }
    }
    /// Native AUX transaction.
    #[must_use]
    pub const fn native(self) -> bool {
        self as u8 & 8 != 0
    }
    /// Data flows from the sink to the source.
    #[must_use]
    pub const fn read(self) -> bool {
        self as u8 & 1 != 0
    }
    /// Retain I²C bus ownership after this command.
    #[must_use]
    pub const fn mot(self) -> bool {
        self as u8 & 4 != 0
    }
}

/// Validated request for one AUX transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    command: Command,
    address: u32,
    count: u8,
}
impl Request {
    /// Validate a native transfer or an I²C transfer to a seven- or ten-bit
    /// slave address. A zero-byte I²C transfer carries only the address.
    pub fn new(command: Command, address: u32, count: usize) -> Result<Self> {
        if count > MAX_PAYLOAD || (count == 0 && command.native()) {
            return Err(Error::Length(count));
        }
        let count = u8::try_from(count).map_err(|_| Error::Length(count))?;
        let last = if command.native() {
            LAST_DPCD + 1 - u32::from(count)
        } else {
            0x3ff
        };
        if address > last {
            return Err(Error::Address(address));
        }
        Ok(Self {
            command,
            address,
            count,
        })
    }
    /// Parse a three-byte address-only or four-byte request header.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let [first, hi, lo, rest @ ..] = bytes else {
            return Err(Error::Short);
        };
        let command = Command::parse(first >> 4)?;
        let address = u32::from_be_bytes([0, first & 15, *hi, *lo]);
        let count = match rest {
            [] => 0,
            [n] => usize::from(*n) + 1,
            _ => return Err(Error::Length(bytes.len())),
        };
        Self::new(command, address, count)
    }
    /// Command for the AUX engine.
    #[must_use]
    pub const fn command(self) -> Command {
        self.command
    }
    /// DPCD byte or I²C address.
    #[must_use]
    pub const fn address(self) -> u32 {
        self.address
    }
    /// Exact payload length.
    #[must_use]
    pub const fn count(self) -> u8 {
        self.count
    }
    /// Construct the request header. An address-only request omits the
    /// length byte. Returns the number of valid bytes.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let n = if self.count == 0 { 3 } else { 4 };
        let out = dst.get_mut(..n).ok_or(Error::Short)?;
        let [_, hi, mid, lo] = self.address.to_be_bytes();
        out[0] = ((self.command as u8) << 4) | hi;
        out[1] = mid;
        out[2] = lo;
        if n == 4 {
            out[3] = self.count - 1;
        }
        Ok(n)
    }
}

/// Native reply or I²C status after a native ACK.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Reply {
    /// Completed successfully.
    Ack = 0,
    /// Unsupported AUX transaction.
    Nack = 1,
    /// Repeat the AUX request later.
    Defer = 2,
    /// The I²C target rejected the request.
    I2cNack = 4,
    /// The bridge needs additional time on the I²C bus.
    I2cDefer = 8,
}
impl Reply {
    /// Decode the reply nibble for a command.
    pub const fn parse(command: Command, reply: u8) -> Result<Self> {
        match reply {
            0 => Ok(Self::Ack),
            1 => Ok(Self::Nack),
            2 => Ok(Self::Defer),
            4 if !command.native() => Ok(Self::I2cNack),
            8 if !command.native() => Ok(Self::I2cDefer),
            _ => Err(Error::Reply(reply)),
        }
    }
}
