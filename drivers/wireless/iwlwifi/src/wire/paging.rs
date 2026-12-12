//! Firmware paging before 22000 (`fw/paging.c` `iwl_alloc_fw_paging_mem()`,
//! `iwl_fill_paging_mem()`, `iwl_send_paging_cmd()`; `fw/img.h`,
//! `fw/api/paging.h` `struct iwl_fw_paging_cmd`).
//!
//! A 9000 image may carry CPU2 code the firmware pages in from host memory:
//! after the paging separator come a CSS section and the paging image. The
//! host copies the CSS into a 4 KiB block and the image into 32 KiB blocks
//! of eight pages each (the last one shorter), and names the blocks in
//! `FW_PAGING_BLOCK_CMD`. From 22000 on the context info carries them
//! instead.

use crate::wire::cmd::{CmdId, group};
use crate::wire::tlv::FW_PAGING_SIZE;

/// `PAGE_2_EXP_SIZE`.
pub const PAGE_2_EXP_SIZE: u32 = 12;
/// `PAGE_PER_GROUP_2_EXP_SIZE`.
pub const PAGE_PER_GROUP_2_EXP_SIZE: u32 = 3;
/// `NUM_OF_PAGE_PER_GROUP`.
pub const NUM_OF_PAGE_PER_GROUP: u32 = 1 << PAGE_PER_GROUP_2_EXP_SIZE;
/// `PAGING_BLOCK_SIZE` (32 KiB).
pub const PAGING_BLOCK_SIZE: u32 = NUM_OF_PAGE_PER_GROUP * FW_PAGING_SIZE;
/// `BLOCK_2_EXP_SIZE`.
pub const BLOCK_2_EXP_SIZE: u32 = PAGE_2_EXP_SIZE + PAGE_PER_GROUP_2_EXP_SIZE;
/// `NUM_OF_FW_PAGING_BLOCKS`: 32 for data and 1 for the CSS.
pub const NUM_OF_FW_PAGING_BLOCKS: usize = 33;
/// `PAGING_CMD_IS_SECURED`.
pub const PAGING_CMD_IS_SECURED: u32 = 1 << 9;
/// `PAGING_CMD_IS_ENABLED`.
pub const PAGING_CMD_IS_ENABLED: u32 = 1 << 8;
/// `FW_PAGING_BLOCK_CMD`.
pub const FW_PAGING_BLOCK_CMD: u8 = 0x4f;
/// Size of `struct iwl_fw_paging_cmd`.
pub const PAGING_CMD_SIZE: usize = 12 + 4 * NUM_OF_FW_PAGING_BLOCKS;

/// The block layout of a paging image of `paging_mem_size` bytes
/// (`iwl_alloc_fw_paging_mem()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PagingLayout {
    /// `num_of_paging_blk`: 32 KiB data blocks (the CSS block not counted).
    pub blocks: u32,
    /// `num_of_pages_in_last_blk`.
    pub pages_in_last: u32,
}

impl PagingLayout {
    /// The layout for `paging_mem_size` (a nonzero multiple of 4 KiB of at
    /// most 32 blocks, as `iwl_parse_tlv_firmware()` checked); `None`
    /// otherwise.
    #[must_use]
    pub const fn new(paging_mem_size: u32) -> Option<Self> {
        if paging_mem_size == 0 || !paging_mem_size.is_multiple_of(FW_PAGING_SIZE) {
            return None;
        }
        let pages = paging_mem_size / FW_PAGING_SIZE;
        let blocks = pages.div_ceil(NUM_OF_PAGE_PER_GROUP);
        if blocks as usize > NUM_OF_FW_PAGING_BLOCKS - 1 {
            return None;
        }
        Some(Self {
            blocks,
            pages_in_last: pages - NUM_OF_PAGE_PER_GROUP * (blocks - 1),
        })
    }
    /// Bytes of host memory: the 4 KiB CSS block and the data blocks.
    #[must_use]
    pub const fn host_bytes(&self) -> usize {
        FW_PAGING_SIZE as usize + self.blocks as usize * PAGING_BLOCK_SIZE as usize
    }
    /// Offset of block `i` (0 is the CSS) in that memory.
    #[must_use]
    pub const fn block_offset(i: u32) -> usize {
        if i == 0 {
            0
        } else {
            FW_PAGING_SIZE as usize + (i as usize - 1) * PAGING_BLOCK_SIZE as usize
        }
    }
    /// Bytes of the paging image block `i` (1-based) takes, as
    /// `iwl_fill_paging_mem()` copies them: a full block, the last one only
    /// its pages.
    #[must_use]
    pub const fn block_len(&self, i: u32) -> usize {
        if i == self.blocks {
            (self.pages_in_last * FW_PAGING_SIZE) as usize
        } else {
            PAGING_BLOCK_SIZE as usize
        }
    }
    /// Does a paging image of `len` bytes fill this layout exactly
    /// (`iwl_fill_paging_mem()`'s "last block contains more data than
    /// expected" and "not enough data" checks)?
    #[must_use]
    pub const fn image_fits(&self, len: usize) -> bool {
        len == (self.blocks as usize - 1) * PAGING_BLOCK_SIZE as usize + self.block_len(self.blocks)
    }
    /// `struct iwl_fw_paging_cmd` naming blocks at bus addresses
    /// `base + block_offset(i)` (`iwl_send_paging_cmd()`).
    #[must_use]
    pub fn encode_cmd(&self, base: u64) -> [u8; PAGING_CMD_SIZE] {
        let mut b = [0u8; PAGING_CMD_SIZE];
        let flags = PAGING_CMD_IS_SECURED | PAGING_CMD_IS_ENABLED | self.pages_in_last;
        b[0..4].copy_from_slice(&flags.to_le_bytes());
        b[4..8].copy_from_slice(&BLOCK_2_EXP_SIZE.to_le_bytes());
        b[8..12].copy_from_slice(&self.blocks.to_le_bytes());
        for i in 0..=self.blocks {
            let a = ((base + Self::block_offset(i) as u64) >> PAGE_2_EXP_SIZE) as u32;
            let o = 12 + 4 * i as usize;
            b[o..o + 4].copy_from_slice(&a.to_le_bytes());
        }
        b
    }
    /// The command id: `WIDE_ID(IWL_ALWAYS_LONG_GROUP, FW_PAGING_BLOCK_CMD)`.
    #[must_use]
    pub const fn cmd_id() -> CmdId {
        CmdId::wide(group::LONG, FW_PAGING_BLOCK_CMD)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        assert_eq!(PAGING_BLOCK_SIZE, 32 * 1024);
        assert_eq!(BLOCK_2_EXP_SIZE, 15);
        assert_eq!(PAGING_CMD_SIZE, 144);
        let l = PagingLayout::new(3 * 4096).unwrap();
        assert_eq!(
            l,
            PagingLayout {
                blocks: 1,
                pages_in_last: 3
            }
        );
        assert_eq!(l.host_bytes(), 4096 + 32 * 1024);
        assert!(l.image_fits(3 * 4096));
        assert!(!l.image_fits(3 * 4096 + 1));
        let l = PagingLayout::new(9 * 4096).unwrap();
        assert_eq!(
            l,
            PagingLayout {
                blocks: 2,
                pages_in_last: 1
            }
        );
        assert_eq!(PagingLayout::block_offset(2), 4096 + 32 * 1024);
        let c = l.encode_cmd(0x1_0000_0000);
        assert_eq!(&c[..12], &[0x01, 0x03, 0, 0, 15, 0, 0, 0, 2, 0, 0, 0]);
        assert_eq!(
            u32::from_le_bytes(c[12..16].try_into().unwrap()),
            0x0010_0000
        );
        assert_eq!(
            u32::from_le_bytes(c[16..20].try_into().unwrap()),
            0x0010_0001
        );
        assert_eq!(
            u32::from_le_bytes(c[20..24].try_into().unwrap()),
            0x0010_0009
        );
        assert!(PagingLayout::new(0).is_none());
        assert!(PagingLayout::new(4097).is_none());
        assert!(PagingLayout::new(33 * 8 * 4096).is_none());
    }

    proptest! {
        /// The blocks partition the image: every block but the last is full,
        /// the last holds 1..=8 pages, and the blocks never overlap.
        #[test]
        fn layout_partitions(pages in 1u32..=256) {
            let l = PagingLayout::new(pages * 4096).unwrap();
            prop_assert!((1..=8).contains(&l.pages_in_last));
            prop_assert_eq!((l.blocks - 1) * 8 + l.pages_in_last, pages);
            prop_assert!(l.image_fits((pages * 4096) as usize));
            let mut end = 4096;
            for i in 1..=l.blocks {
                prop_assert_eq!(PagingLayout::block_offset(i), end);
                prop_assert!(l.block_len(i) <= PAGING_BLOCK_SIZE as usize);
                end += PAGING_BLOCK_SIZE as usize;
            }
            prop_assert_eq!(end, l.host_bytes());
        }
    }
}
