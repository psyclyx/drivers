//! SBC-3 UNMAP parameter lists. Linux `drivers/scsi/sd.c`
//! `sd_setup_unmap_cmnd` emits one descriptor. The format also allows a
//! checked list of non-contiguous extents. Lengths exclude the descriptor
//! header where specified, and all integers are big endian.
use crate::Command;

/// Parameter list header size.
pub const HEADER: usize = 8;
/// Size of an UNMAP block descriptor.
pub const DESCRIPTOR: usize = 16;
/// Maximum number of whole descriptors in a 16-bit parameter length.
pub const MAX_DESCRIPTORS: usize = (u16::MAX as usize - HEADER) / DESCRIPTOR;

/// One logical block interval.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Extent {
    /// First logical block.
    pub lba: u64,
    /// Number of consecutive blocks.
    pub blocks: u32,
}
impl Extent {
    /// Serialize one descriptor with zero reserved bytes.
    #[must_use]
    pub fn bytes(self) -> [u8; DESCRIPTOR] {
        let mut b = [0; DESCRIPTOR];
        b[..8].copy_from_slice(&self.lba.to_be_bytes());
        b[8..12].copy_from_slice(&self.blocks.to_be_bytes());
        b
    }
    /// Decode a descriptor, ignoring its reserved bytes.
    #[must_use]
    pub const fn decode(b: &[u8; DESCRIPTOR]) -> Self {
        Self {
            lba: u64::from_be_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]),
            blocks: u32::from_be_bytes([b[8], b[9], b[10], b[11]]),
        }
    }
    /// Whether a nonempty extent fits within this LUN's block count.
    #[must_use]
    pub fn fits(self, capacity: u64) -> bool {
        self.blocks != 0
            && self
                .lba
                .checked_add(u64::from(self.blocks))
                .is_some_and(|end| end <= capacity)
    }
}

/// Invalid parameter list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Empty, truncated or too large for the 16-bit CDB parameter length.
    Length,
    /// Length fields disagree or the data ends within a descriptor.
    Header,
    /// A descriptor contains an empty or out-of-range interval.
    Range,
    /// The target limits the number of descriptors or total logical blocks.
    Limits,
}

/// Block Limits VPD page constraints in units of logical blocks.
/// Optimal granularity and valid alignment are advisory. Rounding
/// outward would discard unrelated user data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Maximum number of logical blocks summed across all descriptors.
    pub blocks: u32,
    /// Maximum number of block descriptors per command.
    pub descriptors: u32,
    /// Optimal UNMAP granularity. Zero indicates no preference.
    pub granularity: u32,
    /// UNMAP granularity alignment when UGAVALID is set.
    pub alignment: Option<u32>,
}

impl Limits {
    /// Check wire and device limits before returning an exact UNMAP.
    pub fn plan(self, ranges: &[Extent], capacity: u64) -> Result<Plan<'_>, Error> {
        let plan = Plan::new(ranges, capacity)?;
        if ranges.len() > self.descriptors as usize
            || ranges
                .iter()
                .try_fold(self.blocks, |left, r| left.checked_sub(r.blocks))
                .is_none()
        {
            return Err(Error::Limits);
        }
        Ok(plan)
    }
}

/// Validated list for a single command. The transport may impose tighter
/// limits from the Block Limits VPD page or its DMA configuration.
#[derive(Debug, Clone, Copy)]
pub struct Plan<'a> {
    ranges: &'a [Extent],
    len: u16,
}

impl<'a> Plan<'a> {
    /// Validate every range and the CDB's length before starting an UNMAP.
    pub fn new(ranges: &'a [Extent], capacity: u64) -> Result<Self, Error> {
        if ranges.is_empty() || ranges.len() > MAX_DESCRIPTORS {
            return Err(Error::Length);
        }
        if ranges.iter().any(|r| !r.fits(capacity)) {
            return Err(Error::Range);
        }
        Ok(Self {
            ranges,
            len: (HEADER + ranges.len() * DESCRIPTOR) as u16,
        })
    }
    /// The exact extents covered by the header.
    #[must_use]
    pub const fn ranges(self) -> &'a [Extent] {
        self.ranges
    }
    /// Header with the complete data length minus two and the descriptor
    /// length excluding the entire header.
    #[must_use]
    pub fn header(self) -> [u8; HEADER] {
        let mut b = [0; HEADER];
        b[..2].copy_from_slice(&(self.len - 2).to_be_bytes());
        b[2..4].copy_from_slice(&(self.len - HEADER as u16).to_be_bytes());
        b
    }
    /// Matching 10-byte CDB.
    #[must_use]
    pub const fn command(self) -> Command {
        Command::unmap(self.len)
    }
    /// Fill a caller buffer, leaving any unused tail intact.
    pub fn encode(self, buffer: &mut [u8]) -> Result<usize, Error> {
        let len = usize::from(self.len);
        let dst = buffer.get_mut(..len).ok_or(Error::Length)?;
        dst[..HEADER].copy_from_slice(&self.header());
        for (out, range) in dst[HEADER..]
            .as_chunks_mut::<DESCRIPTOR>()
            .0
            .iter_mut()
            .zip(self.ranges)
        {
            *out = range.bytes();
        }
        Ok(len)
    }
}

/// Validate an entire parameter list and return its extents. A target
/// can reject a malformed final descriptor before changing any data.
pub fn decode(
    data: &[u8],
    capacity: u64,
) -> Result<impl ExactSizeIterator<Item = Extent> + Clone + '_, Error> {
    if data.len() < HEADER + DESCRIPTOR || data.len() > usize::from(u16::MAX) {
        return Err(Error::Length);
    }
    let total = usize::from(u16::from_be_bytes([data[0], data[1]])) + 2;
    let descriptors = usize::from(u16::from_be_bytes([data[2], data[3]]));
    let (parts, tail) = data[HEADER..].as_chunks::<DESCRIPTOR>();
    if total != data.len() || descriptors + HEADER != total || !tail.is_empty() {
        return Err(Error::Header);
    }
    if parts.iter().any(|b| !Extent::decode(b).fits(capacity)) {
        return Err(Error::Range);
    }
    Ok(parts.iter().map(Extent::decode))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_one_block_descriptor_and_overflow() {
        let extent = [Extent {
            lba: 0x1020_3040_5060_7080,
            blocks: 0x0123_4567,
        }];
        let plan = Plan::new(&extent, u64::MAX).unwrap();
        let mut b = [0xcc; 25];
        assert_eq!(plan.encode(&mut b), Ok(24));
        assert_eq!(
            b,
            [
                0, 22, 0, 16, 0, 0, 0, 0, 16, 32, 48, 64, 80, 96, 112, 128, 1, 35, 69, 103, 0, 0,
                0, 0, 0xcc
            ]
        );
        assert_eq!(
            plan.command().cdb.as_bytes(),
            &[0x42, 0, 0, 0, 0, 0, 0, 0, 24, 0]
        );
        assert!(
            !Extent {
                lba: u64::MAX,
                blocks: 1
            }
            .fits(u64::MAX)
        );
        assert!(Plan::new(&[], 0).is_err());
        assert_eq!(plan.encode(&mut b[..23]), Err(Error::Length));
        assert_eq!(decode(&b, u64::MAX).err(), Some(Error::Header));
        assert_eq!(decode(&b[..24], 32).err(), Some(Error::Range));
    }

    proptest! {
        #[test]
        fn extent_round_trip(items in prop::collection::vec((0u64..100_000u64,1u32..1000),1..32)) {
            let ranges:std::vec::Vec<_>=items.into_iter().map(|(lba,blocks)|Extent{lba,blocks}).collect();
            let plan=Plan::new(&ranges,101_000).unwrap();
            let mut buf=std::vec![0x44;plan.command().data_len as usize];
            let n=plan.encode(&mut buf).unwrap();
            prop_assert_eq!(n,8+16*ranges.len());
            prop_assert!(decode(&buf,101_000).unwrap().eq(ranges));
        }
    }
}
