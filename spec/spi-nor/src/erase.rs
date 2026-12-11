//! Erase types, erase regions and the erase planner of
//! `drivers/mtd/spi-nor/core.c`: `spi_nor_set_erase_type`, the BFPT sort
//! (`spi_nor_map_cmp_erase_type`, `spi_nor_sort_erase_mask`),
//! `spi_nor_select_uniform_erase`, `spi_nor_find_best_erase_type` and
//! `spi_nor_init_erase_cmd_list`, without the list: [`Plan`] yields one
//! erase command at a time.

use core::fmt;

/// `SNOR_ERASE_TYPE_MAX`.
pub const ERASE_TYPE_MAX: usize = 4;

/// `SZ_4K`: the erase size `MTD_SPI_NOR_USE_4K_SECTORS` prefers.
pub const SZ_4K: u32 = 4096;

/// `struct spi_nor_erase_type`: one Sector Erase instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EraseType {
    /// Bytes erased (a power of two); 0 = not supported or masked out.
    pub size: u32,
    /// The opcode.
    pub opcode: u8,
    /// The index this type had in the BFPT (DWORD 8/9 half-words), which
    /// the Sector Map and 4BAIT tables refer to.
    pub idx: u8,
}

impl EraseType {
    /// An absent type.
    pub const NONE: Self = Self {
        size: 0,
        opcode: 0,
        idx: 0,
    };

    /// `spi_nor_set_erase_type` (with the BFPT index).
    #[must_use]
    pub const fn new(size: u32, opcode: u8, idx: u8) -> Self {
        Self { size, opcode, idx }
    }
    /// Is the type usable (`erase->size != 0`)?
    #[must_use]
    pub const fn is_present(&self) -> bool {
        self.size != 0
    }
    /// `size_shift`: `ffs(size) - 1`.
    #[must_use]
    pub const fn size_shift(&self) -> u32 {
        self.size.trailing_zeros()
    }
    /// `size_mask`: `(1 << size_shift) - 1`, the alignment an address needs.
    #[must_use]
    pub const fn size_mask(&self) -> u32 {
        if self.size == 0 {
            0
        } else {
            (1u32 << self.size_shift()) - 1
        }
    }
}

/// `struct spi_nor_erase_region`: a span of the flash and the erase
/// types (sorted bit positions into [`EraseMap::types`]) that work there.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Start, in bytes from the start of the flash.
    pub offset: u64,
    /// Length in bytes.
    pub size: u64,
    /// Bit `i` set: `EraseMap::types[i]` may erase here.
    pub erase_mask: u8,
    /// The region size is not a multiple of one of its erase types, so the
    /// region is erased whole (`overlaid`).
    pub overlaid: bool,
}

impl Region {
    /// The end of the region (exclusive).
    #[must_use]
    pub const fn end(&self) -> u64 {
        self.offset.saturating_add(self.size)
    }
}

/// `struct spi_nor_erase_map`: the erase types sorted by ascending size
/// (absent ones first) and the uniform region covering the whole flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EraseMap {
    /// The erase types, smallest first after [`EraseMap::from_types`].
    pub types: [EraseType; ERASE_TYPE_MAX],
    /// The whole flash, with the types that can erase all of it.
    pub uniform: Region,
}

impl EraseMap {
    /// A map with no erase type.
    pub const EMPTY: Self = Self {
        types: [EraseType::NONE; ERASE_TYPE_MAX],
        uniform: Region {
            offset: 0,
            size: 0,
            erase_mask: 0,
            overlaid: false,
        },
    };

    /// The uniform map of a flash of `size` bytes with `types` at their
    /// BFPT positions (an absent type has size 0): sorted by size
    /// (`sort(.., spi_nor_map_cmp_erase_type)`, stable here), with the
    /// uniform region's mask sorted along (`spi_nor_init_uniform_erase_map`
    /// + `spi_nor_regions_sort_erase_types`).
    #[must_use]
    pub const fn from_types(types: [EraseType; ERASE_TYPE_MAX], size: u64) -> Self {
        let mut bfpt_mask = 0u8;
        let mut i = 0;
        while i < ERASE_TYPE_MAX {
            if types[i].is_present() {
                bfpt_mask |= 1 << types[i].idx;
            }
            i += 1;
        }
        let mut sorted = types;
        // Insertion sort on four elements: stable, const.
        let mut j = 1;
        while j < ERASE_TYPE_MAX {
            let mut k = j;
            while k > 0 && sorted[k - 1].size > sorted[k].size {
                sorted.swap(k - 1, k);
                k -= 1;
            }
            j += 1;
        }
        let mut map = Self {
            types: sorted,
            uniform: Region {
                offset: 0,
                size,
                erase_mask: 0,
                overlaid: false,
            },
        };
        map.uniform.erase_mask = map.sort_mask(bfpt_mask);
        map
    }

    /// `spi_nor_sort_erase_mask`: a mask of BFPT indices as a mask of
    /// positions in [`EraseMap::types`] (present types only).
    #[must_use]
    pub const fn sort_mask(&self, bfpt_mask: u8) -> u8 {
        let mut sorted = 0;
        let mut i = 0;
        while i < ERASE_TYPE_MAX {
            let t = self.types[i];
            if t.is_present() && t.idx < 8 && bfpt_mask & (1 << t.idx) != 0 {
                sorted |= 1 << i;
            }
            i += 1;
        }
        sorted
    }

    /// `spi_nor_has_uniform_erase`.
    #[must_use]
    pub const fn is_uniform(&self) -> bool {
        self.uniform.erase_mask != 0
    }

    /// `spi_nor_mask_erase_type` for every type `keep` refuses: a caller
    /// whose controller cannot issue an opcode removes it here.
    pub fn retain(&mut self, keep: impl Fn(&EraseType) -> bool) {
        for (i, t) in self.types.iter_mut().enumerate() {
            if t.is_present() && !keep(t) {
                t.size = 0;
                self.uniform.erase_mask &= !(1 << i);
            }
        }
    }

    /// `spi_nor_select_uniform_erase`: the biggest type that erases the
    /// whole flash or, with `prefer_4k` (`MTD_SPI_NOR_USE_4K_SECTORS`,
    /// Linux's default), the 4 KiB one if there is one. Every other type
    /// leaves the uniform mask. `None` (and the map unchanged) if no type
    /// erases the whole flash.
    pub fn select_uniform(&mut self, prefer_4k: bool) -> Option<EraseType> {
        let mut pick = None;
        for i in (0..ERASE_TYPE_MAX).rev() {
            if self.uniform.erase_mask & (1 << i) == 0 || !self.types[i].is_present() {
                continue;
            }
            if prefer_4k && self.types[i].size == SZ_4K {
                pick = Some(i);
                break;
            }
            if pick.is_none() {
                pick = Some(i);
            }
        }
        let i = pick?;
        self.uniform.erase_mask = 1 << i;
        Some(self.types[i])
    }

    /// The biggest present type (`mtd->erasesize` of a non-uniform flash).
    #[must_use]
    pub fn largest(&self) -> Option<EraseType> {
        self.types.iter().rev().find(|t| t.is_present()).copied()
    }

    /// `spi_nor_find_best_erase_type`: the biggest type `region` allows
    /// that fits in `len` and to which `addr` is aligned; for an overlaid
    /// region no smaller than `len`, its biggest allowed type. Returns the
    /// position in [`EraseMap::types`].
    #[must_use]
    pub const fn find_best(&self, region: &Region, addr: u64, len: u64) -> Option<usize> {
        let mut i = ERASE_TYPE_MAX;
        while i > 0 {
            i -= 1;
            if region.erase_mask & (1 << i) == 0 {
                continue;
            }
            let t = self.types[i];
            if !t.is_present() {
                continue;
            }
            if region.overlaid && region.size <= len {
                return Some(i);
            }
            if t.size as u64 > len {
                continue;
            }
            if (addr as u32) & t.size_mask() == 0 {
                return Some(i);
            }
        }
        None
    }

    /// `spi_nor_region_check_overlay`: is `size` not a multiple of one of
    /// the types in `bfpt_mask` (BFPT indices)?
    #[must_use]
    pub const fn overlaid(&self, size: u64, bfpt_mask: u8) -> bool {
        let mut i = 0;
        while i < ERASE_TYPE_MAX {
            let t = self.types[i];
            if t.is_present()
                && t.idx < 8
                && bfpt_mask & (1 << t.idx) != 0
                && size & t.size_mask() as u64 != 0
            {
                return true;
            }
            i += 1;
        }
        false
    }

    /// The erase commands for `len` bytes at `addr` over the uniform
    /// region (`spi_nor_init_erase_cmd_list` on a uniform map).
    #[must_use]
    pub fn plan(&self, addr: u64, len: u64) -> Plan<'_, core::iter::Once<Region>> {
        Plan::new(self, core::iter::once(self.uniform), addr, len)
    }
}

/// One erase command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// The erase opcode.
    pub opcode: u8,
    /// The first byte erased.
    pub addr: u64,
    /// Bytes erased.
    pub size: u64,
}

/// Why an erase cannot be planned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlanError {
    /// No allowed erase type fits `addr` (misaligned start or a tail
    /// shorter than every type): `spi_nor_init_erase_cmd_list`'s
    /// `-EINVAL`, before anything was erased.
    NoEraseType {
        /// The address no type fits.
        addr: u64,
    },
    /// `addr` lies outside every region (Linux's MTD layer refuses such an
    /// erase before the planner runs).
    OutOfRange {
        /// The address.
        addr: u64,
    },
}

impl fmt::Display for PlanError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoEraseType { addr } => write!(f, "no erase type fits {addr:#x}"),
            Self::OutOfRange { addr } => write!(f, "{addr:#x} is outside the flash"),
        }
    }
}

/// The erase commands covering a byte range, one at a time
/// (`spi_nor_init_erase_cmd_list` without the list; the counts it merges
/// are consecutive [`Step`]s here). Validate first with [`Plan::check`]:
/// Linux builds the whole list before erasing anything.
#[derive(Debug, Clone)]
pub struct Plan<'m, R> {
    map: &'m EraseMap,
    regions: R,
    region: Option<Region>,
    addr: u64,
    len: u64,
    failed: bool,
}

impl<'m, R: Iterator<Item = Region>> Plan<'m, R> {
    /// The plan for `len` bytes at `addr` over `regions` (in address order).
    pub fn new(map: &'m EraseMap, mut regions: R, addr: u64, len: u64) -> Self {
        let region = regions.next();
        Self {
            map,
            regions,
            region,
            addr,
            len,
            failed: false,
        }
    }

    /// Bytes not yet planned.
    #[must_use]
    pub const fn remaining(&self) -> u64 {
        self.len
    }
}

impl<R: Iterator<Item = Region> + Clone> Plan<'_, R> {
    /// Walk a copy of the plan: `Ok(commands)` if it covers the range,
    /// the first error otherwise.
    pub fn check(&self) -> Result<usize, PlanError> {
        let mut n = 0;
        for s in self.clone() {
            s?;
            n += 1;
        }
        Ok(n)
    }
}

impl<R: Iterator<Item = Region>> Iterator for Plan<'_, R> {
    type Item = Result<Step, PlanError>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.len == 0 || self.failed {
            return None;
        }
        loop {
            let Some(region) = self.region else {
                self.failed = true;
                return Some(Err(PlanError::OutOfRange { addr: self.addr }));
            };
            if self.addr >= region.end() {
                self.region = self.regions.next();
                continue;
            }
            if self.addr < region.offset {
                self.failed = true;
                return Some(Err(PlanError::OutOfRange { addr: self.addr }));
            }
            let Some(i) = self.map.find_best(&region, self.addr, self.len) else {
                self.failed = true;
                return Some(Err(PlanError::NoEraseType { addr: self.addr }));
            };
            let t = self.map.types[i];
            // linux: spi_nor_init_erase_cmd(): an overlaid region is erased
            // whole. Only when it fits: find_best picks a type for a longer
            // region by alignment alone, and Linux's `len -= cmd->size`
            // would then wrap.
            let size = if region.overlaid && region.size <= self.len {
                region.size
            } else {
                u64::from(t.size)
            };
            let step = Step {
                opcode: t.opcode,
                addr: self.addr,
                size,
            };
            self.addr += size;
            self.len -= size;
            return Some(Ok(step));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn typical() -> EraseMap {
        // BFPT order: 4K/0x20, 64K/0xd8, 32K/0x52 (out of order on purpose).
        EraseMap::from_types(
            [
                EraseType::new(4096, 0x20, 0),
                EraseType::new(65536, 0xd8, 1),
                EraseType::new(32768, 0x52, 2),
                EraseType::NONE,
            ],
            1 << 24,
        )
    }

    #[test]
    fn sorted_with_indices() {
        let m = typical();
        let sizes: [u32; 4] = core::array::from_fn(|i| m.types[i].size);
        assert_eq!(sizes, [0, 4096, 32768, 65536]);
        assert_eq!(m.types[3].idx, 1);
        assert_eq!(m.uniform.erase_mask, 0b1110);
        assert_eq!(m.sort_mask(0b010), 0b1000);
    }

    #[test]
    fn uniform_selection() {
        let mut m = typical();
        assert_eq!(m.select_uniform(true).unwrap().opcode, 0x20);
        assert_eq!(m.uniform.erase_mask, 0b0010);
        let mut m = typical();
        assert_eq!(m.select_uniform(false).unwrap().opcode, 0xd8);
        let mut m = typical();
        m.retain(|t| t.opcode != 0x20);
        assert_eq!(m.select_uniform(true).unwrap().opcode, 0xd8);
        assert_eq!(EraseMap::EMPTY.clone().select_uniform(true), None);
    }

    #[test]
    fn plan_uses_the_biggest_aligned_type() {
        let m = typical();
        let steps: Vec<_> = m.plan(0x1000, 0x20000).map(Result::unwrap).collect();
        let ops: Vec<_> = steps.iter().map(|s| (s.opcode, s.addr, s.size)).collect();
        assert_eq!(
            ops,
            [
                (0x20, 0x1000, 0x1000),
                (0x20, 0x2000, 0x1000),
                (0x20, 0x3000, 0x1000),
                (0x20, 0x4000, 0x1000),
                (0x20, 0x5000, 0x1000),
                (0x20, 0x6000, 0x1000),
                (0x20, 0x7000, 0x1000),
                (0x52, 0x8000, 0x8000),
                (0xd8, 0x10000, 0x10000),
                (0x20, 0x20000, 0x1000),
            ]
        );
        assert_eq!(
            m.plan(0x800, 0x1000).check(),
            Err(PlanError::NoEraseType { addr: 0x800 })
        );
        assert_eq!(
            m.plan((1 << 24) - 0x1000, 0x2000).check(),
            Err(PlanError::OutOfRange { addr: 1 << 24 })
        );
        assert_eq!(m.plan(0, 0).check(), Ok(0));
    }
}
