//! GPI and GCI DMA records. linux: gsi.h, __gsi_populate_tre,
//! __gsi_populate_gci_tre, gsi_process_chan and gsi_tre_flags.
use crate::{Error, Fault, Invalid, Result};
use hw::{ByteSource, Segment};
/// Size of transfer and completion descriptors.
pub const SIZE: usize = 16;
/// GCI completion type with an echoed cookie.
pub const GCI: u8 = 0x28;
/// GCI accepts a 41-bit bus address.
pub const GCI_LIMIT: u64 = 1 << 41;
/// Mask selecting a GCI cookie.
pub const COOKIE: u64 = (1 << 40) - 1;

/// Validate host ring geometry. The low 32 bits of each doorbell suffice
/// for every aligned ring within the 20-bit byte count.
#[must_use]
pub const fn ring(s: Segment) -> bool {
    s.len >= 32
        && s.len < (1 << 20)
        && s.len.is_power_of_two()
        && s.addr.is_aligned(s.len as u64)
        && s.addr.0.checked_add(s.len as u64).is_some()
}
/// Two valid bus intervals intersect.
#[must_use]
pub(crate) const fn overlap(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
/// Decode an aligned low device pointer. Caller supplies validated geometry.
pub const fn index(addr: u32, base: u32, count: u32) -> Option<u32> {
    if addr < base {
        return None;
    }
    let offset = addr - base;
    if offset & 15 != 0 || offset >> 4 >= count {
        None
    } else {
        Some(offset >> 4)
    }
}
/// Is this a complete GPI payload range?
pub const fn payload(s: Segment) -> bool {
    s.len != 0 && s.len <= u16::MAX as u32 && s.addr.0.checked_add(s.len as u64).is_some()
}
/// One component of an atomic transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// Contiguous packet fragment or receive buffer.
    Data(Segment),
    /// IPA immediate command, distinguished by the TRE opcode.
    Immediate {
        /// Opcode including pipeline controls.
        opcode: u16,
        /// Pinned DMA bytes of the command itself.
        payload: Segment,
    },
    /// Explicit GSI no-op to force completion.
    Nop,
}
impl Part {
    /// Range touched by the device.
    pub const fn segment(self) -> Option<Segment> {
        match self {
            Self::Data(s) | Self::Immediate { payload: s, .. } => Some(s),
            Self::Nop => None,
        }
    }
    /// Number of packet bytes represented by this transfer.
    pub const fn bytes(self) -> u32 {
        match self {
            Self::Data(s) => s.len,
            _ => 0,
        }
    }
    /// Encode one component. Only the last component requests a completion.
    #[inline]
    pub fn gpi(self, last: bool, receive: bool, interrupt: bool) -> Result<Tre> {
        let (addr, len, kind) = match self {
            Self::Data(s) if payload(s) => (s.addr.0, s.len as u16, 2u16),
            Self::Immediate { opcode, payload: s } if !receive && opcode != 0 && payload(s) => {
                (s.addr.0, opcode, 3)
            }
            Self::Nop if !receive => (0, 0, 4),
            _ => return Err(Invalid::Part.into()),
        };
        if receive && !last {
            return Err(Invalid::Part.into());
        }
        let control = if last {
            (1 << 9) | (u16::from(receive) << 8) | (u16::from(!interrupt) << 10)
        } else {
            1
        };
        Ok(Tre([
            addr,
            u64::from(len) | (u64::from(control) << 32) | (u64::from(kind) << 48),
        ]))
    }
    /// Coalescing buffers are independent and may return out of order.
    #[inline]
    pub fn gci(self, cookie: u64) -> Result<Tre> {
        let Self::Data(s) = self else {
            return Err(Invalid::Protocol.into());
        };
        if cookie > COOKIE || !payload(s) || s.end() > GCI_LIMIT {
            return Err(Invalid::Part.into());
        }
        Ok(Tre([
            s.addr.0 | (u64::from(s.len) << 48),
            cookie | (8u64 << 48),
        ]))
    }
}
/// Two little-endian 64-bit transfer words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tre(pub [u64; 2]);
impl Tre {
    /// Device image.
    #[inline]
    pub fn bytes(self) -> [u8; SIZE] {
        let mut out = [0; SIZE];
        out[..8].copy_from_slice(&self.0[0].to_le_bytes());
        out[8..].copy_from_slice(&self.0[1].to_le_bytes());
        out
    }
}
/// Firmware completion class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Code {
    /// Successful transfer.
    Success = 1,
    /// End of transfer.
    End = 2,
    /// Elastic receive overflow.
    Overflow = 3,
    /// End of buffer.
    Buffer = 4,
    /// Out of bounds.
    OutOfBounds = 5,
    /// Doorbell mode.
    Doorbell = 6,
    /// Unspecified failure.
    Undefined = 16,
    /// Invalid ring element.
    Descriptor = 17,
}

impl Code {
    /// Decode a firmware completion.
    pub fn decode(v: u8) -> Result<Self> {
        Ok(match v {
            1 => Self::Success,
            2 => Self::End,
            3 => Self::Overflow,
            4 => Self::Buffer,
            5 => Self::OutOfBounds,
            6 => Self::Doorbell,
            16 => Self::Undefined,
            17 => Self::Descriptor,
            _ => return Err(Fault::Event(v).into()),
        })
    }
    /// Normal terminal status.
    pub const fn success(self) -> bool {
        matches!(self, Self::Success | Self::End | Self::Buffer)
    }
}
/// Device-written completion record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// DMA address for GPI or low 40-bit cookie for GCI.
    pub reference: u64,
    /// Completed byte count.
    pub length: u16,
    /// Virtual event identifier for GCI.
    pub vector: Option<u8>,
    /// Completion class.
    pub code: Code,
    /// AP channel index.
    pub channel: u8,
}

impl Event {
    /// Decode an event from a synchronized DMA or byte buffer.
    #[inline]
    pub fn decode(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        if at > src.len() || src.len() - at < SIZE {
            return Err(Invalid::Ring.into());
        }
        let mut reference = src.u64_at(at);
        let vector = if src.u8_at(at + 14) == GCI {
            reference &= COOKIE;
            let id = src.u8_at(at + 10);
            if id > 4 {
                return Err(Error::Device(Fault::Mismatch));
            }
            Some(id)
        } else {
            None
        };
        Ok(Self {
            reference,
            vector,
            length: src.u16_at(at + 8),
            code: Code::decode(src.u8_at(at + 11))?,
            channel: src.u8_at(at + 15),
        })
    }
}
