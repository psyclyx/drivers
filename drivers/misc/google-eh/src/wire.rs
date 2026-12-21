//! Type-zero compression descriptors and DCMD source addressing.
//! linux: eh_regs.h, init_compression_descriptor, eh_setup_dcmd.
use crate::{Error, Fault, Invalid, Result, regs::PENDING};
use hw::{BusAddr, Segment};
/// Uncompressed size in bytes.
pub const PAGE: usize = 4096;
/// Descriptor size and alignment.
pub const DESCRIPTOR: usize = 64;
/// Number of implemented command banks.
pub const MAX_COMMANDS: u8 = 8;
/// One past the highest representable bus byte.
pub const LIMIT: u64 = 1 << 40;
/// Maximum compression queue depth.
pub const MAX_DEPTH: u32 = 32768;

/// One DMA extent, wholly representable by the device.
pub const fn address(addr: BusAddr, len: u64) -> bool {
    len != 0 && len <= LIMIT && addr.0 <= LIMIT - len
}
/// Reject pages with a partial or misaligned physical mapping.
pub const fn page(s: Segment) -> bool {
    s.len as usize == PAGE && s.addr.is_aligned(PAGE as u64) && address(s.addr, PAGE as u64)
}
/// Supported depth exponent in CDESC_LOC.
pub const fn exponent(n: u32) -> Option<u32> {
    if n >= 2 && n <= MAX_DEPTH && n.is_power_of_two() {
        Some(n.trailing_zeros())
    } else {
        None
    }
}
/// Encode an aligned 64..4096 byte block with the size marker at size / 2.
pub const fn encode_block(s: Segment) -> Option<u64> {
    if !s.len.is_power_of_two()
        || s.len < 64
        || s.len as usize > PAGE
        || !s.addr.is_aligned(s.len as u64)
        || !address(s.addr, s.len as u64)
    {
        return None;
    }
    Some(s.addr.0 | ((s.len as u64) >> 1))
}
/// Inverse of [`encode_block`].
pub const fn block(encoded: u64) -> Option<Segment> {
    let bit = encoded.trailing_zeros();
    if bit < 5 || bit > 11 || encoded >= LIMIT {
        return None;
    }
    Some(Segment::new(BusAddr(encoded & (encoded - 1)), 2 << bit))
}
/// Pack DCMD_BUF0. The input mapping must cover the entire natural
/// block, rounded up from the payload length. Use a bounce slot when
/// that extent is unavailable or the address is not aligned.
pub const fn source(s: Segment) -> Option<u64> {
    if s.len == 0 || s.len as usize > PAGE {
        return None;
    }
    let extent = if s.len <= 64 {
        64
    } else {
        s.len.next_power_of_two()
    };
    if !s.addr.is_aligned(extent as u64) || !address(s.addr, extent as u64) {
        return None;
    }
    Some(s.addr.0 | (((extent.trailing_zeros() - 5) as u64) << 60))
}
/// Byte count with optional hash validation.
pub const fn csize(len: u16, hash: Option<u32>) -> Option<u64> {
    if len == 0 || len as usize > PAGE {
        return None;
    }
    let flag = match hash {
        None => 0,
        Some(v) => (v as u64) << 32 | 1,
    };
    Some((len as u64) << 16 | flag)
}
/// Completion distance in the two-color hardware namespace. The
/// [`hw::DescRing`] keeps one spare entry to distinguish full and empty.
pub const fn completed(depth: u32, head: u16, tail: u16, device: u16) -> Option<u32> {
    if exponent(depth).is_none() {
        return None;
    }
    let mask = depth * 2 - 1;
    if (head | tail | device) as u32 > mask {
        return None;
    }
    let submitted = tail.wrapping_sub(head) as u32 & mask;
    let n = device.wrapping_sub(head) as u32 & mask;
    if n > submitted || submitted >= depth {
        return None;
    }
    Some(n)
}
/// Number and shape of blocks offered for each compression result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layout {
    /// One page, usable for an incompressible copy.
    Page,
    /// Adjacent 2048 and 1024 byte blocks on one page.
    Split,
}
impl Layout {
    /// Construct the pending descriptor for one aligned pair of pages.
    pub fn descriptor(self, src: Segment, dst: BusAddr) -> Result<[u8; DESCRIPTOR]> {
        if !page(src) || !page(Segment::new(dst, PAGE as u32)) {
            return Err(Error::Invalid(Invalid::Page));
        }
        let mut raw = [0; DESCRIPTOR];
        let (count, first) = match self {
            Self::Page => (1, 4096),
            Self::Split => (2, 2048),
        };
        let control = src.addr.0 | PENDING | (count << 8);
        raw[8..16].copy_from_slice(&control.to_le_bytes());
        let a = encode_block(Segment::new(dst, first)).ok_or(Error::Invalid(Invalid::Buffer))?;
        raw[16..24].copy_from_slice(&a.to_le_bytes());
        if self == Self::Split {
            let b = encode_block(Segment::new(dst.offset(2048), 1024))
                .ok_or(Error::Invalid(Invalid::Buffer))?;
            raw[24..32].copy_from_slice(&b.to_le_bytes());
        }
        Ok(raw)
    }
    /// Validate the device's status, length and block selection before
    /// computing any pointer into host-owned storage.
    pub fn decode(self, result: u64, control: u64) -> Result<Outcome> {
        let bytes = (result >> 16) as u16;
        let selection = result & 0x3f;
        let bad = Error::Device(Fault::Descriptor);
        match (control >> 1) & 7 {
            1 => {
                let (offset, capacity) = match (self, selection) {
                    (Self::Page, 1) => (0, 4096),
                    (Self::Split, 1) => (0, 2048),
                    (Self::Split, 2) => (2048, 1024),
                    (Self::Split, 3) => (0, 3072),
                    _ => return Err(bad),
                };
                if bytes == 0 || bytes > capacity {
                    return Err(bad);
                }
                Ok(Outcome::Compressed {
                    offset,
                    bytes,
                    hash: (result >> 32) as u32,
                })
            }
            2 if self == Self::Page && selection == 1 => Ok(Outcome::Copied),
            3 => Ok(Outcome::Abort),
            4 => Ok(Outcome::Zero),
            5 => Ok(Outcome::Error),
            6 => Ok(Outcome::Halted),
            _ => Err(bad),
        }
    }
}
/// Device result for a retired compression ticket.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// The engine compressed the page.
    Compressed {
        /// Byte offset in the destination page.
        offset: u16,
        /// Length of valid opaque compressed data.
        bytes: u16,
        /// Hardware hash field.
        hash: u32,
    },
    /// Incompressible input copied into the result page.
    Copied,
    /// Incompressible input. Retain the original page.
    Abort,
    /// Entire input was zero, no payload written.
    Zero,
    /// Command failed, queue processing continues.
    Error,
    /// Command failed and hardware stopped consuming descriptors.
    Halted,
}
impl Outcome {
    /// Number of bytes written to the destination page.
    pub const fn bytes(self) -> usize {
        match self {
            Self::Copied => PAGE,
            Self::Compressed { bytes, .. } => bytes as usize,
            _ => 0,
        }
    }
    pub(crate) const fn offset(self) -> usize {
        match self {
            Self::Compressed { offset, .. } => offset as usize,
            _ => 0,
        }
    }
}
