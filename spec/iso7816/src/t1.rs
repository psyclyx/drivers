//! ISO 7816-3 T=1 character blocks as transported by ST secure elements.
//!
//! The codec validates the node address, control combinations, length,
//! LRC or reflected CRC and the shape of each supervisory message.
//! A link tracks send and receive sequence numbers separately. AOSP:
//! esehal/src/iso7816_t1.c, transport.c and checksum.c.
use crate::{Error, Result};
use core::fmt;
/// Largest T=1 information field. LEN=FF is reserved.
pub const MAX_INFO: usize = 254;
/// NAD, PCB, LEN, information field and up to two checksum bytes.
pub const MAX_BLOCK: usize = 3 + MAX_INFO + 2;
/// Validated three-bit source and destination node addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Address(u8);
impl Address {
    /// GTO SPI host direction, linux: se_gto_open, isot1_bind.
    pub const GTO: Self = Self(0x12);
    /// Source is in the low nibble, destination in the high nibble.
    pub const fn new(source: u8, destination: u8) -> Result<Self> {
        if source > 7 || destination > 7 {
            return Err(Error::Address);
        }
        Ok(Self(source | destination << 4))
    }
    /// Decode a node address without the optional voltage-control bits.
    pub const fn decode(value: u8) -> Result<Self> {
        Self::new(value & 15, value >> 4)
    }
    /// Wire representation.
    pub const fn bits(self) -> u8 {
        self.0
    }
    /// Swap sender and receiver.
    #[must_use]
    pub const fn reversed(self) -> Self {
        Self(self.0.rotate_left(4))
    }
}
/// Block checksum style.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Checksum {
    /// XOR over the prologue and information field.
    Lrc,
    /// Reflected 0x1021 with initial FFFF and no final inversion.
    /// The GTO wire order is high byte first.
    Crc,
}
impl Checksum {
    /// Trailer size in bytes.
    pub const fn width(self) -> usize {
        match self {
            Self::Lrc => 1,
            Self::Crc => 2,
        }
    }
    /// Total length including checksum for an on-wire LEN field.
    pub const fn size(self, len: u8) -> Result<usize> {
        if len == 255 {
            return Err(Error::Length);
        }
        Ok(3 + len as usize + self.width())
    }
    /// Compute the trailer over the prologue and payload.
    pub fn value(self, data: &[u8]) -> u16 {
        match self {
            Self::Lrc => u16::from(data.iter().fold(0, |xor, &byte| xor ^ byte)),
            Self::Crc => hw::crc16::extend(0xffff, data),
        }
    }
}
/// R-block status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Acknowledge {
    /// No error.
    Ready = 0,
    /// Request retransmission after a checksum failure.
    Checksum = 1,
    /// Other protocol error.
    Other = 2,
    /// GTO request to resynchronize.
    Resync = 3,
}
/// S-block exchange.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Function {
    /// Reset sequence numbers.
    Resync = 0,
    /// Negotiate an information field limit.
    Ifs = 1,
    /// Abort the current transfer.
    Abort = 2,
    /// Extend the next block-waiting time.
    Wtx = 3,
    /// GTO warm reset with a TS-less answer in the reply.
    Reset = 5,
}
/// T=1 protocol control byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Control {
    /// I-block.
    Information {
        /// Send sequence bit N(S).
        sequence: bool,
        /// Chaining bit M.
        more: bool,
    },
    /// R-block.
    Receive {
        /// Expected sequence bit N(R).
        next: bool,
        /// Reception outcome.
        status: Acknowledge,
    },
    /// S-block.
    Supervisory {
        /// True for a reply.
        response: bool,
        /// Requested or acknowledged procedure.
        function: Function,
    },
}
impl Control {
    /// Encode the protocol control byte.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Information { sequence, more } => (sequence as u8) << 6 | (more as u8) << 5,
            Self::Receive { next, status } => 0x80 | (next as u8) << 4 | status as u8,
            Self::Supervisory { response, function } => {
                0xc0 | (response as u8) << 5 | function as u8
            }
        }
    }
    /// Reject reserved bits and unimplemented control codes.
    pub const fn decode(pcb: u8) -> Result<Self> {
        match pcb {
            0 | 0x20 | 0x40 | 0x60 => Ok(Self::Information {
                sequence: pcb & 0x40 != 0,
                more: pcb & 0x20 != 0,
            }),
            0x80..=0x83 | 0x90..=0x93 => Ok(Self::Receive {
                next: pcb & 0x10 != 0,
                status: match pcb & 3 {
                    0 => Acknowledge::Ready,
                    1 => Acknowledge::Checksum,
                    2 => Acknowledge::Other,
                    _ => Acknowledge::Resync,
                },
            }),
            0xc0..=0xff => Ok(Self::Supervisory {
                response: pcb & 0x20 != 0,
                function: match pcb & 31 {
                    0 => Function::Resync,
                    1 => Function::Ifs,
                    2 => Function::Abort,
                    3 => Function::Wtx,
                    5 => Function::Reset,
                    _ => return Err(Error::Control),
                },
            }),
            _ => Err(Error::Control),
        }
    }
    fn accepts(self, info: &[u8]) -> bool {
        match self {
            Self::Information { .. } => (1..=MAX_INFO).contains(&info.len()),
            Self::Supervisory {
                function: Function::Ifs,
                ..
            } => matches!(info, [1..=254]),
            Self::Supervisory {
                function: Function::Wtx,
                ..
            } => matches!(info, [1..=255]),
            Self::Supervisory {
                function: Function::Reset,
                response: true,
            } => info.len() <= crate::atr::MAX_BODY,
            _ => info.is_empty(),
        }
    }
}
/// Borrowed T=1 block without application payloads in diagnostics.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Block<'a> {
    /// Node address.
    pub address: Address,
    /// Protocol control.
    pub control: Control,
    /// Information field without checksum.
    pub info: &'a [u8],
}
impl fmt::Debug for Block<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Block")
            .field("address", &self.address)
            .field("control", &self.control)
            .field("length", &self.info.len())
            .finish_non_exhaustive()
    }
}
impl<'a> Block<'a> {
    /// Validate framing, checksum and control. Check the direction and
    /// negotiated maximum separately at the endpoint.
    pub fn parse(bytes: &'a [u8], checksum: Checksum) -> Result<Self> {
        let &[nad, pcb, len] = bytes.first_chunk().ok_or(Error::Short)?;
        if bytes.len() != checksum.size(len)? {
            return Err(Error::Length);
        }
        let end = 3 + usize::from(len);
        let expected = checksum.value(&bytes[..end]).to_be_bytes();
        if bytes[end..] != expected[2 - checksum.width()..] {
            return Err(Error::Checksum);
        }
        let info = &bytes[3..end];
        let control = Control::decode(pcb)?;
        if !control.accepts(info) {
            return Err(Error::Length);
        }
        Ok(Self {
            address: Address::decode(nad)?,
            control,
            info,
        })
    }
    /// Encode one complete block including the selected checksum.
    pub fn encode(self, dst: &mut [u8], checksum: Checksum) -> Result<usize> {
        if !self.control.accepts(self.info) {
            return Err(Error::Length);
        }
        let len = self.info.len() as u8;
        let n = checksum.size(len)?;
        let buf = dst.get_mut(..n).ok_or(Error::Short)?;
        let end = 3 + self.info.len();
        buf[..3].copy_from_slice(&[self.address.bits(), self.control.bits(), len]);
        buf[3..end].copy_from_slice(self.info);
        let check = checksum.value(&buf[..end]).to_be_bytes();
        buf[end..].copy_from_slice(&check[2 - checksum.width()..]);
        Ok(n)
    }
}
