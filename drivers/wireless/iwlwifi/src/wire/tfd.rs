//! Transmit frame descriptors and the scheduler byte-count table of the
//! gen2 transport (`iwl-fh.h` `struct iwl_tfh_tfd`, `struct iwl_tfh_tb`,
//! `struct iwl_bc_tbl_entry`; `tx-gen2.c` `iwl_txq_gen2_set_tb()`,
//! `iwl_pcie_gen2_update_byte_tbl()`).
//!
//! ```text
//! struct iwl_tfh_tfd {                 // 256 bytes
//!     __le16 num_tbs;                  // bits 0-4
//!     struct iwl_tfh_tb {              // 10 bytes, unaligned
//!         __le16 tb_len;
//!         __le64 addr;
//!     } tbs[25];
//!     __le32 __pad;
//! };
//! ```

/// `IWL_TFH_NUM_TBS`.
pub const IWL_TFH_NUM_TBS: usize = 25;
/// Size of `struct iwl_tfh_tfd`.
pub const TFD_SIZE: usize = 256;
/// `log2(TFD_SIZE)`.
pub const TFD_SHIFT: u8 = 8;
/// Size of `struct iwl_tfh_tb`.
pub const TB_SIZE: usize = 10;
/// Offset of `tbs` in `struct iwl_tfh_tfd`.
pub const TBS_OFFSET: usize = 2;
/// `IWL_CMD_QUEUE_SIZE`.
pub const IWL_CMD_QUEUE_SIZE: u32 = 32;
/// `IWL_DEFAULT_QUEUE_SIZE`.
pub const IWL_DEFAULT_QUEUE_SIZE: u32 = 256;
/// `IWL_MGMT_QUEUE_SIZE`.
pub const IWL_MGMT_QUEUE_SIZE: u32 = 16;
/// The largest TB the hardware takes (`IWL_TX_DMA_MASK` aside, a 16-bit
/// length; Linux keeps fragments under a page).
pub const TB_MAX_LEN: u32 = 0xFFFF;

/// `TFD_QUEUE_CB_SIZE(x)`: `ilog2(x) - 3`, the size code of a TFD ring of
/// `x` entries (a power of two, at least 8).
#[must_use]
pub const fn tfd_queue_cb_size(x: u32) -> u32 {
    x.ilog2() - 3
}

/// `RX_QUEUE_CB_SIZE(x)`: `ilog2(x)`.
#[must_use]
pub const fn rx_queue_cb_size(x: u32) -> u32 {
    x.ilog2()
}

/// `iwl_txq_crosses_4g_boundary()`: does `[phys, phys + len)` straddle a
/// 4 GiB line?
#[must_use]
pub const fn crosses_4g_boundary(phys: u64, len: u32) -> bool {
    (phys >> 32) != (phys.wrapping_add(len as u64) >> 32)
}

/// One TFD being built, in a 256-byte image the caller copies to the ring.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Tfd(pub [u8; TFD_SIZE]);

impl Default for Tfd {
    fn default() -> Self {
        Self::new()
    }
}

impl Tfd {
    /// An empty TFD (`memset(tfd, 0, sizeof(*tfd))`).
    #[must_use]
    pub const fn new() -> Self {
        Self([0; TFD_SIZE])
    }
    /// `iwl_txq_gen2_get_num_tbs()`: bits 0-4 of `num_tbs`.
    #[must_use]
    pub const fn num_tbs(&self) -> usize {
        (u16::from_le_bytes([self.0[0], self.0[1]]) & 0x1f) as usize
    }
    /// `iwl_txq_gen2_set_tb()`: append a TB. Fails (TFD unchanged) when the
    /// TFD already holds `max_tbs` TBs.
    pub fn push_tb(&mut self, addr: u64, len: u16, max_tbs: usize) -> Result<usize, TooManyTbs> {
        let idx = self.num_tbs();
        if idx >= max_tbs.min(IWL_TFH_NUM_TBS) {
            return Err(TooManyTbs);
        }
        let o = TBS_OFFSET + idx * TB_SIZE;
        self.0[o..o + 2].copy_from_slice(&len.to_le_bytes());
        self.0[o + 2..o + 10].copy_from_slice(&addr.to_le_bytes());
        self.0[0..2].copy_from_slice(&(idx as u16 + 1).to_le_bytes());
        Ok(idx)
    }
    /// TB `i`: `(addr, len)`.
    #[must_use]
    pub fn tb(&self, i: usize) -> (u64, u16) {
        let o = TBS_OFFSET + i * TB_SIZE;
        let len = u16::from_le_bytes([self.0[o], self.0[o + 1]]);
        let mut a = [0u8; 8];
        a.copy_from_slice(&self.0[o + 2..o + 10]);
        (u64::from_le_bytes(a), len)
    }
    /// Bytes of the TFD in use: `offsetof(tbs) + num_tbs * sizeof(tb)`.
    #[must_use]
    pub const fn filled_len(&self) -> usize {
        TBS_OFFSET + self.num_tbs() * TB_SIZE
    }
    /// The sum of the TB lengths.
    #[must_use]
    pub fn total_len(&self) -> u32 {
        (0..self.num_tbs()).map(|i| u32::from(self.tb(i).1)).sum()
    }
}

/// A TFD with no room for another TB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TooManyTbs;

/// `iwl_pcie_gen2_update_byte_tbl()`: the byte-count table entry for a
/// TFD with `num_tbs` TBs carrying a TX command of `len` bytes.
///
/// The low bits are the length (bytes on AX210 and later, dwords rounded
/// up before), the high bits the number of 64-byte chunks of the TFD the
/// scheduler must fetch, minus one.
#[must_use]
pub const fn byte_count_entry(len: u16, num_tbs: usize, ax210_plus: bool) -> u16 {
    let filled = TBS_OFFSET + num_tbs * TB_SIZE;
    let chunks = filled.div_ceil(64) as u16 - 1;
    if ax210_plus {
        (len & 0x3FFF) | (chunks << 14)
    } else {
        (len.div_ceil(4) & 0xFFF) | (chunks << 12)
    }
}

/// `TFD_QUEUE_BC_SIZE` and friends: entries of the byte-count table a TX
/// queue needs (`iwl_pcie_tx_alloc()`, `trans_pcie->txqs.bc_tbl_size`).
#[must_use]
pub const fn byte_count_table_entries(rx_td: bool, bz_plus: bool) -> u32 {
    if bz_plus {
        1024 * 4
    } else if rx_td {
        1024
    } else {
        256 + 64
    }
}

/// `iwl_txq_space()`: free slots of a queue whose pointers wrap at
/// `max_size` (a power of two) and that has `window` slots.
#[must_use]
pub const fn txq_space(write: u32, read: u32, window: u32, max_size: u32) -> u32 {
    let max = if window < max_size {
        window
    } else {
        max_size - 1
    };
    let used = write.wrapping_sub(read) & (max_size - 1);
    max.saturating_sub(used)
}

/// `iwl_txq_used()`: is `i` between `read` (inclusive) and `write`
/// (exclusive) on a queue wrapping at `max_size`?
#[must_use]
pub const fn txq_used(i: u32, read: u32, write: u32) -> bool {
    if write >= read {
        i >= read && i < write
    } else {
        !(i < read && i >= write)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn tfd_layout() {
        assert_eq!(TBS_OFFSET + IWL_TFH_NUM_TBS * TB_SIZE + 4, TFD_SIZE);
        let mut t = Tfd::new();
        assert_eq!(t.push_tb(0x1234_5678_9abc, 20, 25), Ok(0));
        assert_eq!(t.push_tb(0x1000, 300, 25), Ok(1));
        assert_eq!(t.num_tbs(), 2);
        assert_eq!(
            &t.0[2..12],
            &[20, 0, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12, 0, 0]
        );
        assert_eq!(t.tb(1), (0x1000, 300));
        assert_eq!(t.total_len(), 320);
        assert_eq!(t.push_tb(0, 1, 2), Err(TooManyTbs));
        assert_eq!(tfd_queue_cb_size(32), 2);
        assert_eq!(tfd_queue_cb_size(256), 5);
        assert_eq!(rx_queue_cb_size(512), 9);
    }

    #[test]
    fn byte_count_examples() {
        // 3 TBs: 32 bytes of TFD, one chunk.
        assert_eq!(byte_count_entry(100, 3, true), 100);
        // 7 TBs: 72 bytes, two chunks.
        assert_eq!(byte_count_entry(100, 7, true), 0x64 | (1 << 14));
        assert_eq!(byte_count_entry(101, 7, false), 0x1A | (1 << 12));
    }

    proptest! {
        /// The chunk count covers the filled TFD and no more, and the
        /// length field holds the length (in Linux's units).
        #[test]
        fn byte_count_decodes(len in 0u16..0x3FFF, tbs in 1usize..=25, ax in any::<bool>()) {
            let e = byte_count_entry(len, tbs, ax);
            let filled = TBS_OFFSET + tbs * TB_SIZE;
            let (chunks, l) = if ax { (e >> 14, e & 0x3FFF) } else { (e >> 12, e & 0xFFF) };
            let fetched = (usize::from(chunks) + 1) * 64;
            prop_assert!(fetched >= filled && fetched - filled < 64);
            if ax { prop_assert_eq!(l, len); } else { prop_assert_eq!(l, len.div_ceil(4) & 0xFFF); }
        }

        /// `txq_space` matches counting the used slots of a model queue.
        #[test]
        fn space_matches_model(shift in 3u32..10, read in any::<u32>(), used in 0u32..512, wshift in 3u32..10) {
            let max = 1u32 << shift;
            let window = 1u32 << wshift.min(shift);
            let used = used % max;
            let read = read & (max - 1);
            let write = (read + used) & (max - 1);
            let cap = if window < max { window } else { max - 1 };
            prop_assert_eq!(txq_space(write, read, window, max), cap.saturating_sub(used));
            for i in 0..max {
                let d = i.wrapping_sub(read) & (max - 1);
                prop_assert_eq!(txq_used(i, read, write), d < used);
            }
        }

        #[test]
        fn boundary(phys in any::<u64>(), len in any::<u32>()) {
            let crosses = crosses_4g_boundary(phys, len);
            let end = u128::from(phys) + u128::from(len);
            prop_assert_eq!(crosses, (u128::from(phys) >> 32) != ((end & u128::from(u64::MAX)) >> 32));
        }
    }
}
