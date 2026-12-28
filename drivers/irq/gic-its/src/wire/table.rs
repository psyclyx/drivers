//! The size and shape of a table (`its_parse_indirect_baser`,
//! `its_setup_baser`).

/// The page size of a table register, which is also the size of a second
/// level page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PageSize {
    /// 4 KiB.
    K4,
    /// 16 KiB.
    K16,
    /// 64 KiB.
    K64,
}

impl PageSize {
    /// Largest first, the order in which Linux tries them.
    pub const ALL: [Self; 3] = [Self::K64, Self::K16, Self::K4];
    /// The field value.
    #[must_use]
    pub const fn code(self) -> u64 {
        match self {
            Self::K4 => 0,
            Self::K16 => 1,
            Self::K64 => 2,
        }
    }
    /// Bytes.
    #[must_use]
    pub const fn bytes(self) -> u64 {
        4096 << (2 * self.code())
    }
}

/// `GITS_BASER_PAGES_MAX`.
const PAGES_MAX: u64 = 256;
/// `GITS_LVL1_ENTRY_SIZE`.
pub(crate) const LEVEL1_BYTES: u64 = 8;

/// The shape of one table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Two levels.
    pub indirect: bool,
    /// Bytes of the (first level) table, a multiple of the page size.
    pub bytes: u64,
    /// How many numbers one entry of the first level covers.
    pub covers: u64,
    /// The numbers from 0 that fit.
    pub ids: u64,
}

/// A table for numbers of `bits` bits, `entry` bytes each. Two levels only
/// if `two` and one level needs more than two pages. A table larger than a
/// register can describe holds fewer numbers.
#[must_use]
pub const fn layout(bits: u32, entry: u64, page: PageSize, two: bool) -> Layout {
    let psz = page.bytes();
    let ids = 1u64 << bits;
    let indirect = two && ids * entry > 2 * psz;
    // Linux counts the entries of a page in powers of two (`ilog2`).
    let covers = if indirect {
        1u64 << (psz / entry).ilog2()
    } else {
        1
    };
    let (count, size) = if indirect {
        (ids.div_ceil(covers), LEVEL1_BYTES)
    } else {
        (ids, entry)
    };
    let mut pages = (count * size).div_ceil(psz);
    if pages > PAGES_MAX {
        pages = PAGES_MAX;
    }
    let bytes = pages * psz;
    let fit = bytes / size * covers;
    Layout {
        indirect,
        bytes,
        covers,
        ids: if fit < ids { fit } else { ids },
    }
}
