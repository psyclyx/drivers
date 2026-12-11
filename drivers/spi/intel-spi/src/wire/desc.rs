//! The flash descriptor and what the firmware locked from it: the
//! descriptor's signature, map and component sizes
//! (`intel_spi_read_desc`), the flash regions (`FREG`), the region access
//! permissions (`FRACC`), the protected ranges (`PR`), and Linux's one
//! "BIOS" partition with its write protection (`intel_spi_fill_partition`,
//! `intel_spi_is_protected`).

use crate::regs::{FLVALSIG_MAGIC, FREG_MAX, Fracc, Freg, PR_MAX, Pr, REGION_SHIFT};

/// `FLCOMP_C0DEN_*`: the first component's density, 512 KiB << n for n
/// in 0..=8.
#[must_use]
pub const fn c0den_bytes(flcomp: u32) -> Option<u64> {
    let n = flcomp & 0xf;
    if n <= 8 {
        Some((512 * 1024) << n)
    } else {
        None
    }
}

/// Why the descriptor was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DescError {
    /// `FLVALSIG` is not `FLVALSIG_MAGIC` ("descriptor signature not valid").
    Signature(u32),
    /// `FLCOMP.C0DEN` names no size ("unsupported C0DEN").
    Density(u32),
    /// `FLMAP0.NC` above 1 (more than two components).
    Components(u32),
}

/// What `intel_spi_read_desc` learns from the descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Descriptor {
    /// `FLMAP0`.
    pub flmap0: u32,
    /// `FLCOMP`.
    pub flcomp: u32,
    /// Bytes of the first component (`chip0_size`).
    pub chip0_size: u64,
    /// Flash components (chip selects): 1 or 2.
    pub components: u8,
}

impl Descriptor {
    /// `FLMAP0_FCBA_MASK << 4`: where `FLCOMP` sits in flash.
    #[must_use]
    pub const fn fcba(flmap0: u32) -> u32 {
        (flmap0 & 0xff) << 4
    }

    /// Check the signature (`FLVALSIG`, flash offset 0x10).
    pub const fn check_signature(flvalsig: u32) -> Result<(), DescError> {
        if flvalsig == FLVALSIG_MAGIC {
            Ok(())
        } else {
            Err(DescError::Signature(flvalsig))
        }
    }

    /// Decode `FLMAP0` and `FLCOMP` (read from [`Descriptor::fcba`]).
    pub const fn decode(flmap0: u32, flcomp: u32) -> Result<Self, DescError> {
        let Some(chip0_size) = c0den_bytes(flcomp) else {
            return Err(DescError::Density(flcomp & 0xf));
        };
        let nc = (flmap0 >> 8) & 0b11;
        if nc > 1 {
            return Err(DescError::Components(nc));
        }
        Ok(Self {
            flmap0,
            flcomp,
            chip0_size,
            components: nc as u8 + 1,
        })
    }
}

/// One flash region as `FREG(n)` gives it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Base, in 4 KiB units.
    pub base: u32,
    /// Limit (inclusive), in 4 KiB units.
    pub limit: u32,
}

impl Region {
    /// Decode a `FREG` value.
    #[must_use]
    pub fn decode(v: Freg) -> Self {
        Self {
            base: v.get(Freg::BASE),
            limit: v.get(Freg::LIMIT),
        }
    }
    /// Is region `index` in use? Linux's rule (`intel_spi_fill_partition`):
    /// a base at or above the limit, or a zero limit, is unused; this also
    /// skips a one-block region (base == limit).
    #[must_use]
    pub const fn in_use(&self) -> bool {
        self.base < self.limit && self.limit != 0
    }
    /// First byte.
    #[must_use]
    pub const fn start(&self) -> u64 {
        (self.base as u64) << REGION_SHIFT
    }
    /// One past the last byte (`(limit << 12) + 4096`).
    #[must_use]
    pub const fn end(&self) -> u64 {
        ((self.limit as u64) << REGION_SHIFT) + (1 << REGION_SHIFT)
    }
    /// Does the region contain `addr`?
    #[must_use]
    pub const fn contains(&self, addr: u64) -> bool {
        self.base <= self.limit && addr >= self.start() && addr < self.end()
    }
}

/// One protected range as `PR(n)` gives it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProtectedRange {
    /// Base, in 4 KiB units.
    pub base: u32,
    /// Limit (inclusive), in 4 KiB units.
    pub limit: u32,
    /// `PR_WPE`.
    pub write: bool,
    /// `PR_RPE`.
    pub read: bool,
}

impl ProtectedRange {
    /// Decode a `PR` value.
    #[must_use]
    pub fn decode(v: Pr) -> Self {
        Self {
            base: v.get(Pr::BASE),
            limit: v.get(Pr::LIMIT),
            write: v.is_set(Pr::WPE),
            read: v.is_set(Pr::RPE),
        }
    }
    /// Is the range enabled at all?
    #[must_use]
    pub const fn enabled(&self) -> bool {
        self.write || self.read
    }
    /// Does the range cover `addr`?
    #[must_use]
    pub const fn covers(&self, addr: u64) -> bool {
        addr >= (self.base as u64) << REGION_SHIFT
            && addr < ((self.limit as u64) << REGION_SHIFT) + (1 << REGION_SHIFT)
    }
}

/// `intel_spi_is_protected`: does an enabled protected range lie within
/// `base..=limit` (4 KiB units)? Linux's test is containment of the
/// range in the region, not overlap.
#[must_use]
pub fn is_protected(prs: &[ProtectedRange], base: u32, limit: u32) -> bool {
    prs.iter()
        .any(|p| p.enabled() && p.base >= base && p.limit <= limit)
}

/// The host's region access permissions (`FRACC`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Access {
    /// Bit n: region n readable.
    pub read: u8,
    /// Bit n: region n writable.
    pub write: u8,
}

impl Access {
    /// Decode `FRACC`.
    #[must_use]
    pub fn decode(v: Fracc) -> Self {
        Self {
            read: v.get(Fracc::BRRA) as u8,
            write: v.get(Fracc::BRWA) as u8,
        }
    }
    /// May the host read region `i` (regions past 7 are not in `FRACC`)?
    #[must_use]
    pub const fn can_read(&self, i: usize) -> bool {
        i < 8 && self.read & (1 << i) != 0
    }
    /// May the host write region `i`?
    #[must_use]
    pub const fn can_write(&self, i: usize) -> bool {
        i < 8 && self.write & (1 << i) != 0
    }
}

/// Everything the firmware set up, read once at attach.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// `FREG(0..n)`.
    pub regions: [Region; FREG_MAX],
    /// How many of `regions` the generation has.
    pub nregions: usize,
    /// `PR(0..n)`.
    pub prs: [ProtectedRange; PR_MAX],
    /// How many of `prs` the generation has.
    pub pr_num: usize,
    /// `FRACC`.
    pub access: Access,
}

impl Layout {
    /// The regions the generation has.
    #[must_use]
    pub fn regions(&self) -> &[Region] {
        &self.regions[..self.nregions]
    }
    /// The protected ranges the generation has.
    #[must_use]
    pub fn prs(&self) -> &[ProtectedRange] {
        &self.prs[..self.pr_num]
    }
    /// The in-use region containing `addr`, with its index.
    #[must_use]
    pub fn region_of(&self, addr: u64) -> Option<(usize, Region)> {
        self.regions()
            .iter()
            .enumerate()
            .find(|(_, r)| r.contains(addr))
            .map(|(i, r)| (i, *r))
    }
}

/// Linux's single "BIOS" MTD partition over the first component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Partition {
    /// Bytes from 0 (`None`: `MTDPART_SIZ_FULL`, the whole component,
    /// when the regions reach into the second chip).
    pub size: Option<u64>,
    /// `MTD_WRITEABLE` masked: no write or erase.
    pub read_only: bool,
    /// A region overlaps a protected range (`ispi->protected`).
    pub protected: bool,
}

/// `intel_spi_fill_partition`: from the descriptor region (4 KiB) to the
/// end of the furthest in-use region 1.., read-only unless `writeable`,
/// and read-only when a protected range lies in a region unless
/// `ignore_protection_status`.
#[must_use]
pub fn partition(
    layout: &Layout,
    chip0_size: u64,
    writeable: bool,
    ignore_protection_status: bool,
) -> Partition {
    let mut size = 1u64 << REGION_SHIFT;
    let mut read_only = false;
    let mut protected = false;
    for r in layout.regions().iter().skip(1) {
        if !r.in_use() {
            continue;
        }
        if !writeable || (!ignore_protection_status && is_protected(layout.prs(), r.base, r.limit))
        {
            read_only = true;
            protected = true;
        }
        size = size.max(r.end());
    }
    Partition {
        size: if chip0_size != 0 && size > chip0_size {
            None
        } else {
            Some(size)
        },
        read_only,
        protected,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NONE: Region = Region {
        base: 0x7fff,
        limit: 0,
    };

    fn layout(regions: &[(u32, u32)], prs: &[(u32, u32, bool)]) -> Layout {
        let mut l = Layout {
            regions: [NONE; FREG_MAX],
            nregions: 5,
            prs: [ProtectedRange {
                base: 0,
                limit: 0,
                write: false,
                read: false,
            }; PR_MAX],
            pr_num: 5,
            access: Access {
                read: 0xff,
                write: 0xff,
            },
        };
        for (i, &(base, limit)) in regions.iter().enumerate() {
            l.regions[i] = Region { base, limit };
        }
        for (i, &(base, limit, write)) in prs.iter().enumerate() {
            l.prs[i] = ProtectedRange {
                base,
                limit,
                write,
                read: false,
            };
        }
        l
    }

    #[test]
    fn descriptor() {
        assert_eq!(Descriptor::check_signature(0x0ff0_a55a), Ok(()));
        assert!(Descriptor::check_signature(0xffff_ffff).is_err());
        let d = Descriptor::decode(0x0001_0103, 0x0000_0005).unwrap();
        assert_eq!((d.chip0_size, d.components), (16 << 20, 2));
        assert_eq!(Descriptor::fcba(0x0004_0003), 0x30);
        assert_eq!(Descriptor::decode(0x200, 5), Err(DescError::Components(2)));
        assert_eq!(Descriptor::decode(0, 9), Err(DescError::Density(9)));
    }

    #[test]
    fn partitions() {
        // Descriptor, BIOS at 1 MiB..16 MiB, ME at 4K..1 MiB.
        let l = layout(&[(0, 0), (0x100, 0xfff), (0x1, 0xff)], &[]);
        let p = partition(&l, 16 << 20, true, false);
        assert_eq!(
            p,
            Partition {
                size: Some(16 << 20),
                read_only: false,
                protected: false
            }
        );
        assert!(partition(&l, 16 << 20, false, false).read_only);
        // A protected range inside the BIOS region.
        let l = layout(&[(0, 0), (0x100, 0xfff)], &[(0x200, 0x2ff, true)]);
        let p = partition(&l, 16 << 20, true, false);
        assert!(p.read_only && p.protected);
        assert!(!partition(&l, 16 << 20, true, true).read_only);
        // A range overlapping but not contained: Linux does not count it.
        let l = layout(&[(0, 0), (0x100, 0x1ff)], &[(0x80, 0x180, true)]);
        assert!(!partition(&l, 16 << 20, true, false).read_only);
        // Regions reaching into the second chip.
        let l = layout(&[(0, 0), (0x100, 0x17ff)], &[]);
        assert_eq!(partition(&l, 16 << 20, true, false).size, None);
        assert_eq!(l.region_of(0x10_0000).map(|r| r.0), Some(1));
        assert_eq!(l.region_of(0x500).map(|r| r.0), Some(0));
    }
}
