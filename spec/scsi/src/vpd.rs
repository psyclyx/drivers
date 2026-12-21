//! Block-device Vital Product Data pages. See SPC-4 INQUIRY and
//! SBC-3 Block Limits and Logical Block Provisioning, Linux
//! `sd_read_block_limits`, `sd_read_block_provisioning` and
//! `sd_discard_mode` in `drivers/scsi/sd.c`.
//!
//! All decoders use the number of bytes actually transferred. A page
//! can declare a longer body than the allocation requested. Only fixed
//! fields entirely present in both lengths are read.

use crate::{ReadCapacity16, unmap};
use hw::ByteSource;

/// Supported VPD pages.
pub const SUPPORTED: u8 = 0;
/// Block Limits VPD page.
pub const BLOCK_LIMITS: u8 = 0xb0;
/// Logical Block Provisioning VPD page.
pub const PROVISIONING: u8 = 0xb2;

/// Check for connected direct-access type, requested page, and
/// enough transferred header bytes. Return the advertised page size.
fn length<B: ByteSource + ?Sized>(src: &B, received: usize, code: u8) -> Option<usize> {
    if received > src.len() || received < 4 || src.u8_at(0) != 0 || src.u8_at(1) != code {
        return None;
    }
    Some(4 + usize::from(u16::from_be_bytes(src.array_at(2))))
}

/// A complete directory must fit the buffer to establish a page's
/// absence. A truncated response returns `None`.
#[must_use]
pub fn supported<B: ByteSource + ?Sized>(src: &B, received: usize, page: u8) -> Option<bool> {
    let end = length(src, received, SUPPORTED)?;
    if end > received || end > 260 {
        return None;
    }
    Some((4..end).any(|i| src.u8_at(i) == page))
}

/// Transfer and discard limits, expressed in logical blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlockLimits {
    /// Optimal transfer length granularity.
    pub granularity: u16,
    /// Maximum transfer length.
    pub maximum: u32,
    /// Optimal transfer length.
    pub optimal: u32,
    /// Nonzero UNMAP limits, when the long page is available.
    pub unmap: Option<unmap::Limits>,
}
impl BlockLimits {
    /// Decode the 16-byte prefix and optionally the extended 64 bytes.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(src: &B, received: usize) -> Option<Self> {
        let len = length(src, received, BLOCK_LIMITS)?.min(received);
        if len < 16 {
            return None;
        }
        let word = |off| u32::from_be_bytes(src.array_at(off));
        let unmap = if len >= 64 && word(20) != 0 && word(24) != 0 {
            let align = word(32);
            Some(unmap::Limits {
                blocks: word(20),
                descriptors: word(24),
                granularity: word(28),
                alignment: (align >> 31 != 0).then_some(align & 0x7fff_ffff),
            })
        } else {
            None
        };
        Some(Self {
            granularity: u16::from_be_bytes(src.array_at(6)),
            maximum: word(8),
            optimal: word(12),
            unmap,
        })
    }
}

/// The transport can choose the provisioning command indicated here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Provisioning {
    /// LBPU. UNMAP supported.
    pub unmap: bool,
    /// LBPWS. WRITE SAME(16) with UNMAP supported.
    pub write_same16: bool,
    /// LBPWS10. WRITE SAME(10) with UNMAP supported.
    pub write_same10: bool,
}
impl Provisioning {
    /// Decode the Logical Block Provisioning VPD header.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(src: &B, received: usize) -> Option<Self> {
        if length(src, received, PROVISIONING)?.min(received) < 8 {
            return None;
        }
        let flags = src.u8_at(5);
        Some(Self {
            unmap: flags & 0x80 != 0,
            write_same16: flags & 0x40 != 0,
            write_same10: flags & 0x20 != 0,
        })
    }
}

/// Select UNMAP as in Linux `sd_discard_mode`. The absence of page
/// 0xb2 permits the older LBPME plus nonzero block limits convention.
/// Callers must treat a failed query for an advertised page as an error.
#[must_use]
pub fn discard(
    capacity: ReadCapacity16,
    limits: BlockLimits,
    provisioning: Option<Provisioning>,
) -> Option<unmap::Limits> {
    if capacity.lbpme && provisioning.is_none_or(|p| p.unmap) {
        limits.unmap
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn inquiry_and_pages_can_use_the_full_allocation() {
        let c = crate::Command::inquiry_page(SUPPORTED, 260);
        assert_eq!(c.cdb.as_bytes(), [0x12, 1, 0, 1, 4, 0]);
        assert_eq!(c.cdb.allocation_length(), Some(260));
        let mut d = [0; 260];
        d[2] = 1;
        for (i, b) in d[4..].iter_mut().enumerate() {
            *b = i as u8;
        }
        assert_eq!(supported(&d, 260, 0xff), Some(true));
        for n in 0..260 {
            assert_eq!(supported(&d, n, 0xb0), None);
        }
        d[2] = 0;
        d[3] = 2;
        assert_eq!(supported(&d, 6, 0xb0), Some(false));
        d[0] = 0x7f;
        assert_eq!(supported(&d, 6, 0xb0), None);
    }

    #[test]
    fn a_transfer_limited_to_the_short_page_never_reports_stale_unmap_limits() {
        let mut b = [0xff; 64];
        b[..4].copy_from_slice(&[0, BLOCK_LIMITS, 0, 60]);
        for n in 0..16 {
            assert_eq!(BlockLimits::parse(&b, n), None);
        }
        for n in 16..64 {
            assert_eq!(BlockLimits::parse(&b, n).unwrap().unmap, None);
        }
        assert_eq!(
            BlockLimits::parse(&b, 64).unwrap().unmap.unwrap().alignment,
            Some(0x7fff_ffff)
        );
        b[3] = 12;
        assert_eq!(BlockLimits::parse(&b, 64).unwrap().unmap, None);
        assert_eq!(BlockLimits::parse(&b, 65), None);
        b[3] = 60;
        b[20..24].fill(0);
        assert_eq!(BlockLimits::parse(&b, 64).unwrap().unmap, None);
        b[1] = PROVISIONING;
        assert!(Provisioning::parse(&b, 8).unwrap().unmap);
        assert_eq!(Provisioning::parse(&b, 7), None);
    }
    proptest! {
        #[test]
        fn unmap_budget_is_per_command(n in any::<u32>(), first in 1..u32::MAX,second in 1..u32::MAX){
            let limit=unmap::Limits{blocks:n,descriptors:2,granularity:0,alignment:None};
            let ranges=[unmap::Extent{lba:0,blocks:first},unmap::Extent{lba:1<<32,blocks:second}];
            prop_assert_eq!(limit.plan(&ranges,u64::MAX).is_ok(),u64::from(first)+u64::from(second)<=u64::from(n));
            let small=unmap::Limits{descriptors:1,..limit};
            prop_assert_eq!(small.plan(&ranges,u64::MAX).err(),Some(unmap::Error::Limits));
        }
    }
}
