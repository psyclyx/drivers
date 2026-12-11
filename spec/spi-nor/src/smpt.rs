//! The Sector Map Parameter Table (JESD216 §6.5, `spi_nor_parse_smpt` and
//! friends in `drivers/mtd/spi-nor/sfdp.c`): configuration detection
//! commands, the map they select, and the map's regions.
//!
//! Linux runs the detection reads itself and allocates the regions; here
//! [`detection`] lists the reads for the caller to run, [`map_id`] folds
//! their results, [`SectorMap::select`] finds the map, and the regions are
//! an iterator over the table the caller keeps.

use crate::erase::{EraseMap, Region};
use crate::sfdp::SfdpError;

/// `SMPT_DESC_TYPE_MAP`: a map descriptor (clear: a detection command).
pub const SMPT_DESC_TYPE_MAP: u32 = 1 << 1;
/// `SMPT_DESC_END`: the last descriptor.
pub const SMPT_DESC_END: u32 = 1 << 0;
/// `SMPT_CMD_READ_DUMMY_IS_VARIABLE`.
pub const SMPT_CMD_READ_DUMMY_IS_VARIABLE: u8 = 0xf;

/// `SMPT_CMD_ADDRESS_LEN_*`: the address length of a detection read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AddrLen {
    /// No address.
    None,
    /// Three bytes.
    Three,
    /// Four bytes.
    Four,
    /// The flash's current address mode (`addr_mode_nbytes`).
    Current,
}

impl AddrLen {
    /// The byte count, given the current address mode's.
    #[must_use]
    pub const fn nbytes(self, current: u8) -> u8 {
        match self {
            Self::None => 0,
            Self::Three => 3,
            Self::Four => 4,
            Self::Current => current,
        }
    }
}

/// One configuration detection command: read one byte with `opcode` at
/// `addr` and test `data_mask`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detect {
    /// The read opcode (`SMPT_CMD_OPCODE`).
    pub opcode: u8,
    /// Address length (`SMPT_CMD_ADDRESS_LEN_*`).
    pub addr_len: AddrLen,
    /// Dummy cycles; [`SMPT_CMD_READ_DUMMY_IS_VARIABLE`] means the current
    /// read's (`SMPT_CMD_READ_DUMMY`).
    pub dummy: u8,
    /// The bit of the byte read that is this command's map-id bit
    /// (`SMPT_CMD_READ_DATA`).
    pub data_mask: u8,
    /// The address (the descriptor's second dword).
    pub addr: u32,
}

impl Detect {
    /// Decode a detection descriptor's two dwords.
    #[must_use]
    pub const fn decode(d0: u32, d1: u32) -> Self {
        Self {
            opcode: (d0 >> 8) as u8,
            addr_len: match (d0 >> 22) & 0b11 {
                0 => AddrLen::None,
                1 => AddrLen::Three,
                2 => AddrLen::Four,
                _ => AddrLen::Current,
            },
            dummy: ((d0 >> 16) & 0xf) as u8,
            data_mask: (d0 >> 24) as u8,
            addr: d1,
        }
    }
    /// `spi_nor_smpt_read_dummy` without fixups: the dummy cycles to use
    /// given the current read's.
    #[must_use]
    pub const fn dummy_cycles(&self, current: u8) -> u8 {
        if self.dummy == SMPT_CMD_READ_DUMMY_IS_VARIABLE {
            current
        } else {
            self.dummy
        }
    }
}

/// The detection commands at the head of the table, in order (they always
/// precede the map descriptors).
pub fn detection(smpt: &[u32]) -> impl Iterator<Item = Detect> + Clone + '_ {
    smpt.as_chunks::<2>()
        .0
        .iter()
        .take_while(|c| c[0] & SMPT_DESC_TYPE_MAP == 0)
        .map(|c| Detect::decode(c[0], c[1]))
}

/// Fold the bytes the detection reads returned into the map id
/// (`map_id = map_id << 1 | !!(byte & mask)`, first command most
/// significant).
pub fn map_id(results: impl IntoIterator<Item = (Detect, u8)>) -> u8 {
    results
        .into_iter()
        .fold(0u8, |id, (d, b)| id << 1 | u8::from(b & d.data_mask != 0))
}

/// `SMPT_MAP_REGION_COUNT`: regions in the map whose header is `h`.
#[must_use]
pub const fn region_count(h: u32) -> usize {
    (((h >> 16) & 0xff) + 1) as usize
}

/// `SMPT_MAP_ID`.
#[must_use]
pub const fn map_id_of(h: u32) -> u8 {
    (h >> 8) as u8
}

/// `SMPT_MAP_REGION_SIZE`: bytes in a region dword (units of 256).
#[must_use]
pub const fn region_size(r: u32) -> u64 {
    (((r >> 8) as u64) + 1) * 256
}

/// `SMPT_MAP_REGION_ERASE_TYPE`: the region's erase types as a BFPT-index
/// mask.
#[must_use]
pub const fn region_erase_mask(r: u32) -> u8 {
    (r & 0xf) as u8
}

/// The configuration map in use: the table and where its descriptor is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SectorMap<'a> {
    smpt: &'a [u32],
    at: usize,
}

impl<'a> SectorMap<'a> {
    /// `spi_nor_get_map_in_use`: the map descriptor whose id is `id`
    /// (from [`map_id`]; 0 when there are no detection commands). `None`
    /// when no map matches or the table ends early.
    #[must_use]
    pub fn select(smpt: &'a [u32], id: u8) -> Option<Self> {
        let mut i = 2 * detection(smpt).count();
        while i < smpt.len() {
            let h = smpt[i];
            if map_id_of(h) == id {
                // Every region dword must be in the table (Linux reads past
                // a truncated one).
                return (i + region_count(h) < smpt.len()).then_some(Self { smpt, at: i });
            }
            if h & SMPT_DESC_END != 0 {
                return None;
            }
            i += region_count(h) + 1;
        }
        None
    }

    /// The map's header dword.
    #[must_use]
    pub fn header(&self) -> u32 {
        self.smpt[self.at]
    }

    /// The raw region dwords.
    #[must_use]
    pub fn region_dwords(&self) -> &'a [u32] {
        &self.smpt[self.at + 1..=self.at + region_count(self.header())]
    }

    /// The regions, consecutive from offset 0, with their erase masks
    /// sorted into `map`'s order and the overlay rule applied
    /// (`spi_nor_init_non_uniform_erase_map` +
    /// `spi_nor_regions_sort_erase_types`).
    pub fn regions(self, map: &EraseMap) -> impl Iterator<Item = Region> + Clone + 'a {
        let map = *map;
        let mut offset = 0u64;
        self.region_dwords().iter().map(move |&r| {
            let size = region_size(r);
            let bfpt_mask = region_erase_mask(r);
            let region = Region {
                offset,
                size,
                erase_mask: map.sort_mask(bfpt_mask),
                overlaid: map.overlaid(size, bfpt_mask),
            };
            offset += size;
            region
        })
    }

    /// Apply the map to `map` (`spi_nor_init_non_uniform_erase_map`): the
    /// uniform mask becomes the types every region allows, and the types
    /// no region allows are masked out. A map allowing no type is an
    /// error and leaves `map` unchanged.
    pub fn apply(&self, map: &mut EraseMap) -> Result<(), SfdpError> {
        let mut uniform = 0xffu8;
        let mut any = 0u8;
        for &r in self.region_dwords() {
            uniform &= region_erase_mask(r);
            any |= region_erase_mask(r);
        }
        if any == 0 {
            return Err(SfdpError::SectorMap);
        }
        map.uniform.erase_mask = map.sort_mask(uniform);
        for t in &mut map.types {
            if t.idx >= 8 || any & (1 << t.idx) == 0 {
                t.size = 0;
            }
        }
        Ok(())
    }

    /// The flash size the regions add up to.
    #[must_use]
    pub fn size(&self) -> u64 {
        self.region_dwords().iter().map(|&r| region_size(r)).sum()
    }
}
