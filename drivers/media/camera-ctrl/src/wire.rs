//! Camera offsets, values and immutable transaction lists.
//! Scalar words are big-endian. Batches are transferred byte-for-byte.
use crate::{Invalid, Result};
use core::time::Duration;
use hw::Bound;

/// Size of a register index or data word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Width {
    /// One byte.
    U8 = 1,
    /// Two bytes.
    U16 = 2,
    /// Three bytes.
    U24 = 3,
    /// Four bytes.
    U32 = 4,
}
impl Width {
    /// Number of bytes on the bus.
    #[inline]
    #[must_use]
    pub const fn bytes(self) -> usize {
        self as usize
    }
    /// Largest representable value.
    #[inline]
    #[must_use]
    pub const fn mask(self) -> u32 {
        u32::MAX >> (32 - self as u32 * 8)
    }
    /// Last legal register index for this transport.
    #[inline]
    #[must_use]
    pub const fn last(self, spi: bool) -> u32 {
        self.mask() >> (spi as u8)
    }
    /// Pack an address with the LWIS SPI direction bit when requested.
    #[inline]
    pub fn address(self, offset: u32, spi: bool, write: bool) -> Result<Packed> {
        if spi && !matches!(self, Self::U8 | Self::U16) {
            return Err(crate::Unsupported::SpiWidth.into());
        }
        if offset > self.last(spi) {
            return Err(Invalid::Offset(offset).into());
        }
        let flag = if spi && write {
            1 << (self.bytes() * 8 - 1)
        } else {
            0
        };
        self.pack(offset | flag)
    }
    /// Validate and pack a data word.
    #[inline]
    pub fn pack(self, value: u32) -> Result<Packed> {
        if value > self.mask() {
            return Err(Invalid::Value(value).into());
        }
        Ok(Packed {
            bytes: value.to_be_bytes(),
            width: self,
        })
    }
    /// Decode exactly one word.
    #[inline]
    pub fn unpack(self, data: &[u8]) -> Result<u32> {
        if data.len() != self.bytes() {
            return Err(Invalid::Length(data.len()).into());
        }
        let mut raw = [0; 4];
        raw[4 - data.len()..].copy_from_slice(data);
        Ok(u32::from_be_bytes(raw))
    }
}

/// A ready-to-send register address or scalar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packed {
    bytes: [u8; 4],
    width: Width,
}
impl Packed {
    /// Significant bytes in bus order.
    #[inline]
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[4 - self.width.bytes()..]
    }
}

/// Register index and width of its payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Register {
    /// Register address, before transport framing.
    pub offset: u32,
    /// Width of one value.
    pub width: Width,
}
impl Register {
    /// Use a width different from the target's native setting.
    #[must_use]
    pub const fn new(offset: u32, width: Width) -> Self {
        Self { offset, width }
    }
    /// A write with no post-write delay.
    #[must_use]
    pub const fn set(self, value: u32) -> Write {
        Write {
            reg: self,
            value,
            delay: Duration::ZERO,
        }
    }
}

/// One random register write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// Destination.
    pub reg: Register,
    /// Unshifted raw register value.
    pub value: u32,
    /// Wait after the write has completed.
    pub delay: Duration,
}

impl Write {
    // Single scalar bus framing shared by immediate and sequenced writes.
    pub(crate) fn encode(self, offset: Width, spi: bool, frame: &mut [u8; 8]) -> Result<usize> {
        let prefix = offset.address(self.reg.offset, spi, true)?;
        let word = self.reg.width.pack(self.value)?;
        let n = prefix.bytes().len();
        let end = n + word.bytes().len();
        frame[..n].copy_from_slice(prefix.bytes());
        frame[n..end].copy_from_slice(word.bytes());
        Ok(end)
    }
}

/// A guarded access, such as group hold, streaming or a calibration
/// page enable. The release is retained until successfully sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gate {
    /// Open command.
    pub enable: Write,
    /// Close command.
    pub release: Write,
}

/// A target identity rule. Linux `cam_sensor_id_by_mask` treats zero
/// as a full-width mask and right-aligns the selected field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Chip ID location.
    pub reg: Register,
    /// Bits to compare, or zero for all bits.
    pub mask: u32,
    /// Right-aligned expected value.
    pub expected: u32,
}
impl Identity {
    /// Effective comparison mask.
    #[must_use]
    pub const fn effective(self) -> u32 {
        if self.mask == 0 {
            self.reg.width.mask()
        } else {
            self.mask
        }
    }
    /// Select and right-align the identity field.
    #[inline]
    #[must_use]
    pub const fn extract(self, raw: u32) -> u32 {
        let mask = self.effective();
        (raw & mask) >> mask.trailing_zeros()
    }
}

/// Repeated register check with an explicit bound.
#[derive(Debug, Clone, Copy)]
pub struct Poll {
    /// Register to sample.
    pub reg: Register,
    /// Significant bits to compare.
    pub mask: u32,
    /// Desired masked value.
    pub expected: u32,
    /// Watchdog and sampling interval.
    pub bound: Bound,
}
impl Poll {
    /// Interpret Qualcomm camera `data_mask` as bits to ignore.
    #[must_use]
    pub const fn ignoring(reg: Register, ignored: u32, expected: u32, bound: Bound) -> Self {
        Self {
            reg,
            mask: reg.width.mask() & !ignored,
            expected,
            bound,
        }
    }
    /// Test one sampled value.
    #[inline]
    #[must_use]
    pub const fn matches(self, value: u32) -> bool {
        value & self.mask == self.expected
    }
}

/// Interpretation of a multi-byte message when the adapter limit is
/// shorter than the requested data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Addressing {
    /// Require a single bus transaction, including any internal protocol.
    Single,
    /// A contiguous byte array. Increment the index between chunks.
    Linear,
    /// A fixed FIFO port. Repeat the original index for every chunk.
    Port,
}
impl Addressing {
    /// Validate the complete byte span before issuing any messages.
    #[inline]
    pub fn check(self, offset: u32, len: usize, last: u32, limit: u16) -> Result<()> {
        if offset > last {
            return Err(Invalid::Offset(offset).into());
        }
        if len == 0
            || limit == 0
            || match self {
                Self::Single => len > usize::from(limit),
                Self::Linear => len - 1 > (last - offset) as usize,
                Self::Port => false,
            }
        {
            return Err(Invalid::Length(len).into());
        }
        Ok(())
    }
    /// Address used after transferring the given number of bytes.
    #[inline]
    #[must_use]
    pub fn next(self, offset: u32, done: usize) -> Option<u32> {
        if self == Self::Linear {
            offset.checked_add(u32::try_from(done).ok()?)
        } else {
            Some(offset)
        }
    }
}

/// An immutable camera control command. Reads append bytes to the
/// caller's output buffer in command order.
#[derive(Debug, Clone, Copy)]
pub enum Command<'a> {
    /// Read one scalar in wire order.
    Read(Register),
    /// Write one scalar.
    Write(Write),
    /// Read, replace selected fields and write the result.
    Modify {
        /// Word to update.
        reg: Register,
        /// Bits replaced.
        mask: u32,
        /// New bits in register position.
        value: u32,
    },
    /// Wait for a masked value.
    Poll(Poll),
    /// Append raw bytes from a linear window or FIFO.
    ReadBatch {
        /// First index.
        offset: u32,
        /// Number of bytes requested.
        len: usize,
        /// Splitting policy.
        addressing: Addressing,
    },
    /// Transfer raw bytes as supplied.
    WriteBatch {
        /// First index.
        offset: u32,
        /// Untouched payload.
        bytes: &'a [u8],
        /// Splitting policy.
        addressing: Addressing,
    },
    /// Write a fresh little-endian nanosecond timestamp to an OIS device.
    Timestamp(u32),
    /// Explicit device delay.
    Delay(Duration),
}

/// Storage needed to execute a validated list.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Need {
    /// Total result bytes.
    pub output: usize,
    /// Largest complete batch write, including the address prefix.
    pub scratch: usize,
}
