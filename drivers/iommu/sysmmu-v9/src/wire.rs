//! Samsung short descriptors with 36-bit addresses. Stream fields
//! follow samsung_sysmmu_v9.h. linux: make_sysmmu_pte, lv2set_page.
use crate::{Error, Invalid, Result};
use iommu::{PageSizes, Prot};
/// Small page.
pub const SMALL: u64 = 4096;
/// Large page.
pub const LARGE: u64 = 65536;
/// Section.
pub const SECTION: u64 = 1 << 20;
/// First address above the aperture.
pub const LIMIT: u64 = 1 << 36;
/// Hardware page sizes.
pub const SIZES: PageSizes = PageSizes(SMALL | LARGE | SECTION);
/// One 32-bit entry for each of 65536 sections.
pub const ROOT: usize = 256 * 1024;
/// 256 small-page entries in a single section.
pub const TABLE: usize = 1024;
/// Translation permission behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Permissions {
    /// Enforce individual AP bits.
    Strict,
    /// Set the write bit for readable mappings.
    ReadImpliesWrite,
    /// Use both AP bits for every mapping.
    Permissive,
}

impl Permissions {
    /// Access and shareability bits for either table level.
    pub fn attributes(self, prot: Prot, section: bool) -> Result<u32> {
        if !prot.intersects(Prot::READ | Prot::WRITE) {
            return Err(Invalid::Access.into());
        }
        let read = prot.contains(Prot::READ) || self == Self::Permissive;
        let write = prot.contains(Prot::WRITE)
            || self == Self::Permissive
            || (read && self == Self::ReadImpliesWrite);
        let shared = prot.contains(Prot::CACHE) && !prot.contains(Prot::PRIV);
        let attrs = (u32::from(read) << 2) | (u32::from(write) << 3) | (u32::from(shared) << 4);
        Ok(if section { attrs << 2 } else { attrs })
    }
}
/// Check the exclusive end of a nonempty aligned interval.
#[inline]
pub fn end(addr: u64, bytes: u64, bits: u8) -> Result<u64> {
    if bytes == 0 || (addr | bytes) & (SMALL - 1) != 0 || !matches!(bits, 32 | 36) {
        return Err(Invalid::Range(addr).into());
    }
    addr.checked_add(bytes)
        .filter(|&end| end <= 1 << bits)
        .ok_or(Error::Invalid(Invalid::Range(addr)))
}
/// Cover a byte-granular I/O request with a page-aligned mapping.
/// Preserve the original in-page offset at both ends.
pub fn cover(iova: u64, pa: u64, len: u64) -> Result<(u64, u64, u64)> {
    if len == 0 || (iova ^ pa) & 4095 != 0 {
        return Err(Invalid::Range(iova).into());
    }
    let off = iova & 4095;
    let size = len
        .checked_add(off)
        .and_then(|n| n.checked_next_multiple_of(SMALL))
        .ok_or(Error::Invalid(Invalid::Range(iova)))?;
    end(iova - off, size, 36)?;
    end(pa - off, size, 36)?;
    Ok((iova - off, pa - off, size))
}
/// Leaf base, AP and type. Arguments already checked by the domain.
#[inline]
#[must_use]
pub const fn leaf(pa: u64, size: u64, attrs: u32) -> u32 {
    (pa >> 4) as u32 | attrs | if size == LARGE { 1 } else { 2 }
}
/// Recover physical address from a leaf and the original virtual address.
#[inline]
#[must_use]
pub const fn address(entry: u32, size: u64, va: u64) -> u64 {
    let mask = size.wrapping_sub(1);
    ((entry as u64) << 4) & !mask | va & mask
}
/// Inclusive page pair, shifted by four, with the end trigger.
#[inline]
#[must_use]
pub const fn invalidate(first: u64, last: u64) -> [u32; 2] {
    [
        (first >> 4) as u32 & 0xffff_ff00,
        ((last >> 4) as u32 & 0xffff_ff00) | 1,
    ]
}
/// Register integration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Shared walker, per-context AP bits and non-cacheable tables.
    System,
    /// PCIe shareability override and stall mode.
    Pcie,
}

/// Prefetch direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Prefetch {
    /// Descending.
    Descending,
    /// Ascending.
    Ascending,
    /// Predictive.
    Predict,
}

/// Stream TLB association and read-ahead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tlb {
    /// Shared TLB index.
    pub shared: u8,
    /// Private TLB index.
    pub private: u8,
    /// Enable second-stage prefetch.
    pub stage2: bool,
    /// Fetch size in entries, power of two up to 64.
    pub burst: u8,
    /// Fetch direction.
    pub direction: Prefetch,
    /// Prefetch into the shared TLB.
    pub prefetch_shared: bool,
    /// Prefetch into the private TLB.
    pub prefetch_private: bool,
}

impl Tlb {
    /// No prefetch and TLB pair zero.
    pub const DEFAULT: Self = Self {
        shared: 0,
        private: 0,
        stage2: false,
        burst: 1,
        direction: Prefetch::Descending,
        prefetch_shared: false,
        prefetch_private: false,
    };
    /// Pack only supported stream fields.
    pub fn encode(self, mode: Mode) -> Result<u32> {
        if !self.burst.is_power_of_two() || self.burst > 64 || (mode == Mode::Pcie && self.stage2) {
            return Err(Invalid::Stream.into());
        }
        Ok((u32::from(self.shared) << 24)
            | (u32::from(self.private) << 16)
            | (u32::from(self.stage2) << 8)
            | (self.burst.trailing_zeros() << 4)
            | ((self.direction as u32) << 2)
            | (u32::from(self.prefetch_shared) << 1)
            | u32::from(self.prefetch_private))
    }
}
/// Stream match direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Direction {
    /// Neither.
    None,
    /// Reads.
    Read,
    /// Writes.
    Write,
    /// Reads and writes.
    Both,
}

/// Optional match entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Match {
    /// SID value.
    pub id: u32,
    /// SID mask.
    pub mask: u32,
    /// Transaction direction.
    pub direction: Direction,
}

/// One configuration in a selected private MMU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// Selector.
    pub pmmu: u8,
    /// Entry zero is the default.
    pub index: u8,
    /// Cache selection.
    pub tlb: Tlb,
    /// None selects the default or clears a match.
    pub filter: Option<Match>,
}

impl Stream {
    /// Decode the four register words for a selected PMMU and slot.
    /// The default slot has only CFG and uses zeros in the other words.
    /// Reject reserved bits and values that cannot round-trip in this mode.
    /// linux: samsung_sysmmu_v9.h and __sysmmu_set_stream.
    pub fn decode(mode: Mode, pmmu: u8, index: u8, words: [u32; 4]) -> Result<Self> {
        let [cfg, compare, id, mask] = words;
        let tlb = Tlb {
            shared: (cfg >> 24) as u8,
            private: (cfg >> 16) as u8,
            stage2: cfg & 256 != 0,
            burst: 1 << ((cfg >> 4) & 7),
            direction: match (cfg >> 2) & 3 {
                0 => Prefetch::Descending,
                1 => Prefetch::Ascending,
                2 => Prefetch::Predict,
                _ => return Err(Invalid::Stream.into()),
            },
            prefetch_shared: cfg & 2 != 0,
            prefetch_private: cfg & 1 != 0,
        };
        let filter = if compare | id | mask == 0 {
            None
        } else {
            Some(Match {
                id,
                mask,
                direction: match (compare >> 8) & 3 {
                    0 => Direction::None,
                    1 => Direction::Read,
                    2 => Direction::Write,
                    _ => Direction::Both,
                },
            })
        };
        let value = Self {
            pmmu,
            index,
            tlb,
            filter,
        };
        if value.words(mode)? != words {
            return Err(Invalid::Stream.into());
        }
        Ok(value)
    }

    /// Return CFG, MATCH_CFG, SID and MASK.
    pub fn words(self, mode: Mode) -> Result<[u32; 4]> {
        if self.index == u8::MAX || self.pmmu >= 8 {
            return Err(Invalid::Stream.into());
        }
        let cfg = self.tlb.encode(mode)?;
        if let Some(m) = self.filter {
            if self.index == 0 {
                return Err(Invalid::Stream.into());
            }
            let valid = u32::from(mode == Mode::System);
            Ok([cfg, ((m.direction as u32) << 8) | valid, m.id, m.mask])
        } else {
            Ok([cfg, 0, 0, 0])
        }
    }
}
