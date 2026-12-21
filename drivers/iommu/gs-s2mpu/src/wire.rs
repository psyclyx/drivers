//! Google S2MPU v9 protection descriptors.
//! linux: kvm_s2mpu.h and io-mpt-s2mpu.c.
use crate::{Error, Invalid, Result};
use iommu::Prot;

/// Address space ends at 64 GiB.
pub const LIMIT: u64 = 1 << 36;
/// One first-level entry spans 1 GiB.
pub const REGION: u64 = 1 << 30;
/// Physical gigabytes 4 through 33 are hardwired read-only entries
/// with no DMA permission.
pub const WRITABLE: usize = 34;
/// Compact array index for a programmable gigabyte.
#[must_use]
pub const fn slot(gb: u8) -> Option<usize> {
    match gb {
        0..=3 => Some(gb as usize),
        34..=63 => Some(gb as usize - 30),
        _ => None,
    }
}
/// Inverse of [`slot`] for indices below [`WRITABLE`].
#[must_use]
pub const fn gigabyte(index: usize) -> Option<u8> {
    match index {
        0..=3 => Some(index as u8),
        4..WRITABLE => Some((index + 30) as u8),
        _ => None,
    }
}
/// Secondary table granule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Granule {
    /// Four KiB.
    K4,
    /// Sixty-four KiB.
    K64,
}

impl Granule {
    /// Minimum interval size.
    #[must_use]
    pub const fn bytes(self) -> u64 {
        match self {
            Self::K4 => 4096,
            Self::K64 => 65536,
        }
    }
    /// Table allocation for one gigabyte at four bits per entry.
    #[must_use]
    pub const fn table_bytes(self) -> usize {
        (REGION / self.bytes() / 2) as usize
    }
    /// Entry count.
    #[must_use]
    pub const fn count(self) -> u32 {
        (REGION / self.bytes()) as u32
    }
    /// L1 link selecting an SMPT with this granularity.
    #[must_use]
    pub const fn link(self) -> u32 {
        1 | ((self as u32) << 3)
    }
}
/// Stage-2 physical access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Permission {
    /// Deny all.
    None,
    /// Device reads.
    Read,
    /// Device writes.
    Write,
    /// Read and write.
    Both,
}

impl Permission {
    /// Convert from DMA-layer permissions.
    #[must_use]
    pub const fn from_prot(prot: Prot) -> Self {
        Self::from_bits(prot.0)
    }
    /// Decode the two AP bits.
    #[must_use]
    pub const fn from_bits(v: u32) -> Self {
        match v & 3 {
            0 => Self::None,
            1 => Self::Read,
            2 => Self::Write,
            _ => Self::Both,
        }
    }
    /// Coarse 1 GiB region.
    #[must_use]
    pub const fn coarse(self) -> u32 {
        (self as u32) << 1
    }
    /// Four-bit granule descriptor.
    #[must_use]
    pub const fn nibble(self, g: Granule) -> u32 {
        ((self as u32) << 2) | (g as u32)
    }
    /// Eight identical permission entries in one word.
    #[must_use]
    pub const fn word(self, g: Granule) -> u32 {
        self.nibble(g) * 0x1111_1111
    }
}
/// Extract one of the eight AP pairs from a word.
#[inline]
#[must_use]
pub const fn extract(word: u32, index: u32) -> Permission {
    Permission::from_bits(word >> ((index & 7) * 4 + 2))
}
/// Lane mask for a word intersecting a half-open interval.
#[inline]
#[must_use]
pub const fn lanes(word: u32, start: u32, end: u32) -> u32 {
    let first = word.saturating_mul(8);
    let lo = start.saturating_sub(first);
    let hi = end.saturating_sub(first);
    if hi <= lo || lo >= 8 {
        return 0;
    }
    let top = if hi >= 8 {
        u32::MAX
    } else {
        (1 << (hi * 4)) - 1
    };
    top & (u32::MAX << (lo * 4))
}
/// L1 descriptor image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Address in 16-byte units.
    pub address: u32,
    /// Link or coarse permission.
    pub attr: u32,
}
impl Entry {
    /// No secondary table and no permissions.
    pub const DENY: Self = Self {
        address: 0,
        attr: 0,
    };
}
/// Validate an exact range. Requests crossing the hardwired hole are
/// rejected before any descriptor is changed.
#[inline]
pub fn last(start: u64, len: u64, g: Granule) -> Result<u64> {
    let end = start
        .checked_add(len)
        .ok_or(Error::Invalid(Invalid::Range))?;
    if len == 0
        || end > LIMIT
        || (start | len) & (g.bytes() - 1) != 0
        || (start < 34 * REGION && end > 4 * REGION)
    {
        return Err(Invalid::Range.into());
    }
    Ok(end - 1)
}
/// Assign one four-bit context descriptor per selected VID, low first.
#[must_use]
pub const fn context_word(mut vids: u8) -> u32 {
    let mut result = 0;
    let mut shift = 0;
    while vids != 0 {
        result |= (8 | vids.trailing_zeros()) << shift;
        vids &= vids - 1;
        shift += 4;
    }
    result
}
