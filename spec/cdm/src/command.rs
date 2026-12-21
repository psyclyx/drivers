//! Opcode fields from `cam_cdm_util.h` and the instruction layouts
//! in `cam_cdm_util.c`. Inputs are host-order values.
use crate::{Error, Result};

/// Dword-aligned DMA window with a 16-bit inclusive byte length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    addr: u32,
    last: u16,
}
impl Span {
    /// Check the first and last byte against the 32-bit DMA aperture.
    #[inline]
    pub fn new(addr: u64, bytes: usize) -> Result<Self> {
        let last = bytes
            .checked_sub(1)
            .and_then(|v| u16::try_from(v).ok())
            .ok_or(Error::Length)?;
        if !bytes.is_multiple_of(4) {
            return Err(Error::Length);
        }
        let addr = u32::try_from(addr).map_err(|_| Error::Address)?;
        if !addr.is_multiple_of(4) || addr.checked_add(u32::from(last)).is_none() {
            return Err(Error::Address);
        }
        Ok(Self { addr, last })
    }
    /// DMA base address in bytes.
    #[must_use]
    pub const fn addr(self) -> u32 {
        self.addr
    }
    /// Actual transfer length in bytes.
    #[must_use]
    pub const fn bytes(self) -> usize {
        self.last as usize + 1
    }
    /// Inclusive hardware length field.
    #[must_use]
    pub const fn field(self) -> u16 {
        self.last
    }
}

/// Direct memory interface upload type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Dmi {
    /// Ordinary DMI data port.
    Native = 1,
    /// 32-bit LUT words.
    Word = 10,
    /// 64-bit LUT words.
    Double = 11,
}

/// End-of-work signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Interrupt {
    /// Write the complete inline interrupt value.
    Shared(u32),
    /// Update only the byte allocated to one dispatch FIFO.
    Fifo {
        /// FIFO index, 0 to 3.
        index: u8,
        /// Completion tag.
        tag: u8,
    },
}
impl Interrupt {
    /// Generate an interrupt record as in `cdm_write_genirq`.
    #[inline]
    pub fn words(self) -> Result<[u32; 2]> {
        Ok(match self {
            Self::Shared(value) => [0x0600_0000, value],
            Self::Fifo { index, tag } if index < 4 => [
                0x0600_0001 | (u32::from(index) << 1),
                u32::from(tag) << (8 * index),
            ],
            Self::Fifo { .. } => return Err(Error::Field),
        })
    }
}

/// Composite event operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Composite {
    /// Await the selected event set.
    Wait = 12,
    /// Clear latched events.
    Clear = 13,
    /// Wait with prefetch disabled.
    PrefetchDisable = 14,
}

/// One instruction, borrowing inline register data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command<'a> {
    /// Set the current camera-relative register base.
    Base(u32),
    /// Write increasing register offsets in steps of four bytes.
    Continuous {
        /// First byte offset.
        offset: u32,
        /// Values in increasing offset order.
        values: &'a [u32],
    },
    /// List of register byte offsets and values.
    Random(&'a [[u32; 2]]),
    /// Execute the dwords in a referenced command list.
    Indirect(Span),
    /// Upload lookup-table data.
    Dmi {
        /// Port type and transfer granularity.
        mode: Dmi,
        /// DMI register byte offset relative to the current base.
        offset: u32,
        /// Table selector.
        select: u8,
        /// Source data.
        source: Span,
    },
    /// Generate an interrupt carrying data.
    Irq(Interrupt),
    /// Event wait with an optional inline register write.
    Wait {
        /// Event identifier.
        id: u8,
        /// Event mask.
        mask: u8,
        /// Enable the inline write.
        inline: bool,
        /// Target register offset.
        offset: u32,
        /// Register value.
        data: u32,
    },
    /// Performance counter control, two-bit field.
    Performance(u8),
    /// Operation on up to 64 composite events.
    Composite {
        /// Wait or clear operation.
        op: Composite,
        /// Event selector.
        id: u8,
        /// Low and high event masks.
        masks: [u32; 2],
    },
}

#[inline]
fn count(n: usize) -> Result<u32> {
    if n == 0 || n > usize::from(u16::MAX) {
        return Err(Error::Length);
    }
    Ok(n as u32)
}
#[inline]
fn register(offset: u32) -> Result<u32> {
    if offset & 0xff00_0003 == 0 {
        Ok(offset)
    } else {
        Err(Error::Register(offset))
    }
}

/// Validated fixed prefix followed by optional borrowed dwords.
pub(crate) struct Encoding<'a> {
    header: [u32; 3],
    n: usize,
    tail: &'a [u32],
}
impl Encoding<'_> {
    pub(crate) const fn first(&self) -> u32 {
        self.header[0]
    }
    pub(crate) const fn len(&self) -> usize {
        self.n + self.tail.len()
    }
    pub(crate) fn store(&self, dst: &mut [u32]) {
        dst[0] = self.header[0];
        if self.n > 1 {
            dst[1] = self.header[1];
        }
        if self.n > 2 {
            dst[2] = self.header[2];
        }
        for (out, &value) in dst[self.n..].iter_mut().zip(self.tail) {
            *out = value;
        }
    }
}

impl<'a> Command<'a> {
    #[inline]
    pub(crate) fn encoding(self) -> Result<Encoding<'a>> {
        let mut tail: &[u32] = &[];
        let (n, header) = match self {
            Self::Base(base) => (1, [0x0800_0000 | register(base)?, 0, 0]),
            Self::Continuous { offset, values } => {
                let n = count(values.len())?;
                register(offset)?;
                register(offset + (n - 1) * 4)?;
                tail = values;
                (2, [0x0300_0000 | n, offset, 0])
            }
            Self::Random(pairs) => {
                let n = count(pairs.len())?;
                for &[off, _] in pairs {
                    register(off)?;
                }
                tail = pairs.as_flattened();
                (1, [0x0400_0000 | n, 0, 0])
            }
            Self::Indirect(src) => (2, [0x0500_0000 | u32::from(src.field()), src.addr(), 0]),
            Self::Dmi {
                mode,
                offset,
                select,
                source,
            } => {
                if mode == Dmi::Double && !source.bytes().is_multiple_of(8) {
                    return Err(Error::Length);
                }
                (
                    3,
                    [
                        ((mode as u32) << 24) | u32::from(source.field()),
                        source.addr(),
                        register(offset)? | (u32::from(select) << 24),
                    ],
                )
            }
            Self::Irq(irq) => {
                let [word, data] = irq.words()?;
                (2, [word, data, 0])
            }
            Self::Wait {
                id,
                mask,
                inline,
                offset,
                data,
            } => (
                3,
                [
                    0x0700_0000
                        | (u32::from(inline) << 23)
                        | (u32::from(id) << 8)
                        | u32::from(mask),
                    register(offset)?,
                    data,
                ],
            ),
            Self::Performance(p) if p < 4 => (1, [0x0900_0000 | u32::from(p), 0, 0]),
            Self::Performance(_) => return Err(Error::Field),
            Self::Composite { op, id, masks } => (
                3,
                [
                    ((op as u32) << 24) | (u32::from(id) << 8),
                    masks[0],
                    masks[1],
                ],
            ),
        };
        Ok(Encoding { header, n, tail })
    }
    /// Check the instruction and return its exact size in dwords.
    #[inline]
    pub fn words(self) -> Result<usize> {
        Ok(self.encoding()?.len())
    }
    /// Store one complete instruction and return the dwords used.
    #[inline]
    pub fn encode(self, dst: &mut [u32]) -> Result<usize> {
        let e = self.encoding()?;
        if dst.len() < e.len() {
            return Err(Error::Capacity);
        }
        e.store(dst);
        Ok(e.len())
    }
}
