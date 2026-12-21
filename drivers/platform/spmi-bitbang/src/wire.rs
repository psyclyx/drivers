//! Register command and frame encoding.
//!
//! linux: include/linux/spmi.h command definitions, spmi_bit_bang.c
//! spmi_send_frame, spmi_send_command_frame and spmi_cmd_seq_*.
use crate::{Invalid, Result};

/// Register address format. The simple register command carries the
/// offset in its command byte. The other two use separate address frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Address {
    /// One byte at an address in 0 through 31.
    Register(u8),
    /// Up to 16 bytes in page zero.
    Extended(u8),
    /// Up to eight bytes within a single 256-byte peripheral page.
    Long(u16),
}
/// One command or data frame including its odd parity bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    word: u16,
    width: u8,
}
impl Frame {
    const fn new(payload: u16, width: u8) -> Self {
        let parity = 1 ^ (payload.count_ones() as u16 & 1);
        Self {
            word: payload << 1 | parity,
            width: width + 1,
        }
    }
    /// Construct one eight-bit data or address frame.
    pub const fn data(byte: u8) -> Self {
        Self::new(byte as u16, 8)
    }
    /// Bits to clock, most significant bit first, parity in bit zero.
    pub const fn word(self) -> u16 {
        self.word
    }
    /// Number of clocks on the wire.
    pub const fn width(self) -> u8 {
        self.width
    }
    /// Check a complete nine-bit receive frame before extracting data.
    pub const fn decode(word: u16) -> Option<u8> {
        if word < 512 && word.count_ones() & 1 == 1 {
            Some((word >> 1) as u8)
        } else {
            None
        }
    }
}
/// Validated fixed command prefix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Command {
    frame: Frame,
    address: [u8; 2],
    n: u8,
    read: bool,
    count: u8,
}
impl Command {
    /// Validate before driving either pin. Length minus one uses all
    /// three long-command bits, matching SPMI and Linux's arbiter driver.
    pub fn new(sid: u8, address: Address, read: bool, len: usize) -> Result<Self> {
        if sid > 15 {
            return Err(Invalid::Slave(sid).into());
        }
        let (opcode, bytes, n) = match address {
            Address::Register(a) if a < 32 && len == 1 => {
                (if read { 0x60 } else { 0x40 } | a, [0; 2], 0)
            }
            Address::Extended(a) if (1..=16).contains(&len) && len <= 256 - usize::from(a) => {
                (if read { 0x20 } else { 0 } | (len - 1) as u8, [a, 0], 1)
            }
            Address::Long(a) if spmi::fits(a as u8, len) => (
                if read { 0x38 } else { 0x30 } | (len - 1) as u8,
                a.to_be_bytes(),
                2,
            ),
            _ => return Err(Invalid::Span.into()),
        };
        Ok(Self {
            frame: Frame::new(u16::from_be_bytes([sid, opcode]), 12),
            address: bytes,
            n,
            read,
            count: len as u8,
        })
    }
    /// Command frame including SID, opcode, optional count and parity.
    pub const fn frame(self) -> Frame {
        self.frame
    }
    /// Additional address bytes in wire order.
    pub fn address(&self) -> &[u8] {
        &self.address[..usize::from(self.n)]
    }
    /// Minimum number of half periods including arbitration, SSC, both
    /// park cycles and the write ACK where applicable.
    pub const fn half_periods(self) -> u16 {
        53 + 18 * (self.n as u16 + self.count as u16) + if self.read { 4 } else { 6 }
    }
}
