//! Transmit frame descriptors and the scheduler byte-count tables of both
//! transports (`iwl-fh.h` `struct iwl_tfh_tfd`, `struct iwl_tfd`,
//! `struct iwl_bc_tbl_entry`; `tx-gen2.c` `iwl_txq_gen2_set_tb()`,
//! `iwl_pcie_gen2_update_byte_tbl()`; `tx.c` `iwl_pcie_gen1_tfd_set_tb()`,
//! `iwl_txq_gen1_update_byte_cnt_tbl()`, `iwl_txq_gen1_inval_byte_cnt_tbl()`).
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
//!
//! struct iwl_tfd {                     // 128 bytes (7000-9000)
//!     u8 __reserved1[3];
//!     u8 num_tbs;                      // bits 0-4
//!     struct iwl_tfd_tb {              // 6 bytes, unaligned
//!         __le32 lo;                   // address bits 31:0
//!         __le16 hi_n_len;             // len << 4 | address bits 35:32
//!     } tbs[20];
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

// ---------------------------------------------------------------------
// The gen1 TFD (7000, 8000, 9000)
// ---------------------------------------------------------------------

/// `IWL_NUM_OF_TBS`: TBs in a gen1 TFD.
pub const IWL_NUM_OF_TBS: usize = 20;
/// Size of `struct iwl_tfd`.
pub const TFD_GEN1_SIZE: usize = 128;
/// Size of `struct iwl_tfd_tb`.
pub const TB_GEN1_SIZE: usize = 6;
/// Offset of `tbs` in `struct iwl_tfd` (after `__reserved1[3]`, `num_tbs`).
pub const TBS_GEN1_OFFSET: usize = 4;
/// `TFD_QUEUE_SIZE_MAX`: a gen1 TFD ring always has this many entries.
pub const TFD_QUEUE_SIZE_MAX: u32 = 256;
/// `TFD_QUEUE_SIZE_BC_DUP`: the first entries of a gen1 byte-count table
/// are mirrored past its end for the scheduler's wrap-around.
pub const TFD_QUEUE_SIZE_BC_DUP: u32 = 64;
/// `IWL_TX_DMA_MASK`: gen1 DMA reaches 36 address bits.
pub const IWL_TX_DMA_BITS: u32 = 36;
/// The largest gen1 TB (`hi_n_len` keeps 12 bits of length).
pub const TB_GEN1_MAX_LEN: u32 = 0xFFF;
/// `IWL_TX_CRC_SIZE` + `IWL_TX_DELIMITER_SIZE` (`tx.c`).
pub const IWL_TX_CRC_AND_DELIMITER: u32 = 8;
/// `TX_CMD_SEC_MSK`.
pub const TX_CMD_SEC_MSK: u8 = 0x07;
/// `TX_CMD_SEC_WEP`.
pub const TX_CMD_SEC_WEP: u8 = 0x01;
/// `TX_CMD_SEC_CCM`.
pub const TX_CMD_SEC_CCM: u8 = 0x02;
/// `TX_CMD_SEC_TKIP`.
pub const TX_CMD_SEC_TKIP: u8 = 0x03;

/// Does `[addr, addr + len)` lie below 2^36 (`IWL_TX_DMA_MASK`)?
#[must_use]
pub const fn fits_36_bits(addr: u64, len: u64) -> bool {
    match addr.checked_add(len) {
        Some(end) => end <= 1 << IWL_TX_DMA_BITS,
        None => false,
    }
}

/// The two TFD layouts and the queue arithmetic that goes with them
/// (`trans_pcie->txqs.tfd`, `iwl_txq_get_tfd()`, `iwl_txq_inc_wr_ptr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TfdFormat {
    /// `struct iwl_tfd` (7000-9000): 128 bytes, 20 TBs of 36-bit address and
    /// 12-bit length; the ring has [`TFD_QUEUE_SIZE_MAX`] entries indexed by
    /// the full pointer; the write pointer goes out as `ptr | queue << 8`.
    Gen1,
    /// `struct iwl_tfh_tfd` (22000 and later): 256 bytes, 25 TBs of 64-bit
    /// address; the ring has `n_window` entries indexed by the pointer
    /// modulo the window; `ptr | queue << 16`.
    Tfh,
}

impl TfdFormat {
    /// Bytes per TFD (`trans_pcie->txqs.tfd.size`).
    #[must_use]
    pub const fn size(self) -> usize {
        match self {
            TfdFormat::Gen1 => TFD_GEN1_SIZE,
            TfdFormat::Tfh => TFD_SIZE,
        }
    }
    /// TBs per TFD (`trans_pcie->txqs.tfd.max_tbs`).
    #[must_use]
    pub const fn max_tbs(self) -> usize {
        match self {
            TfdFormat::Gen1 => IWL_NUM_OF_TBS,
            TfdFormat::Tfh => IWL_TFH_NUM_TBS,
        }
    }
    /// TFDs in a ring of `window` slots whose pointers wrap at `max`
    /// (`iwl_pcie_txq_alloc()`: `max_tfd_queue_size` on gen1).
    #[must_use]
    pub const fn ring_entries(self, window: u32, max: u32) -> u32 {
        match self {
            TfdFormat::Gen1 => max,
            TfdFormat::Tfh => window,
        }
    }
    /// Bytes of TFD ring for `window` slots wrapping at `max`.
    #[must_use]
    pub const fn ring_bytes(self, window: u32, max: u32) -> usize {
        self.ring_entries(window, max) as usize * self.size()
    }
    /// `iwl_txq_get_tfd()`: the TFD index of pointer `ptr`.
    #[must_use]
    pub const fn ring_index(self, ptr: u32, window: u32) -> u32 {
        match self {
            TfdFormat::Gen1 => ptr,
            TfdFormat::Tfh => ptr & (window - 1),
        }
    }
    /// The `HBUS_TARG_WRPTR` value for queue `queue` at write pointer
    /// `write` (`iwl_pcie_txq_inc_wr_ptr()` / `iwl_txq_inc_wr_ptr()`).
    #[must_use]
    pub const fn doorbell(self, queue: u16, write: u32) -> u32 {
        match self {
            TfdFormat::Gen1 => (write & 0xff) | ((queue as u32) << 8),
            TfdFormat::Tfh => write | ((queue as u32) << 16),
        }
    }
    /// Can one TB carry `[addr, addr + len)`?
    #[must_use]
    pub const fn tb_ok(self, addr: u64, len: u32) -> bool {
        match self {
            TfdFormat::Gen1 => len <= TB_GEN1_MAX_LEN && fits_36_bits(addr, len as u64),
            TfdFormat::Tfh => len <= TB_MAX_LEN && !crosses_4g_boundary(addr, len),
        }
    }
}

/// A TFD of either format being built (the image the queue copies to its
/// ring; [`TfdFormat::size`] bytes of it are used).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TfdImage {
    /// The bytes.
    pub bytes: [u8; TFD_SIZE],
    /// The layout.
    pub format: TfdFormat,
}

impl TfdImage {
    /// An empty TFD (`memset(tfd, 0, size)`).
    #[must_use]
    pub const fn new(format: TfdFormat) -> Self {
        Self {
            bytes: [0; TFD_SIZE],
            format,
        }
    }
    /// The bytes that go to the ring.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.format.size()]
    }
    /// `iwl_txq_gen1_tfd_get_num_tbs()` / `iwl_txq_gen2_get_num_tbs()`.
    #[must_use]
    pub const fn num_tbs(&self) -> usize {
        match self.format {
            TfdFormat::Gen1 => (self.bytes[3] & 0x1f) as usize,
            TfdFormat::Tfh => (u16::from_le_bytes([self.bytes[0], self.bytes[1]]) & 0x1f) as usize,
        }
    }
    /// `iwl_pcie_gen1_tfd_set_tb()` / `iwl_txq_gen2_set_tb()`: append a TB
    /// (the caller has checked [`TfdFormat::tb_ok`]). Fails, unchanged, on
    /// a full TFD.
    pub fn push_tb(&mut self, addr: u64, len: u16) -> Result<usize, TooManyTbs> {
        let idx = self.num_tbs();
        if idx >= self.format.max_tbs() {
            return Err(TooManyTbs);
        }
        match self.format {
            TfdFormat::Gen1 => {
                let o = TBS_GEN1_OFFSET + idx * TB_GEN1_SIZE;
                let hi_n_len = (len << 4) | ((addr >> 32) & 0xF) as u16;
                self.bytes[o..o + 4].copy_from_slice(&(addr as u32).to_le_bytes());
                self.bytes[o + 4..o + 6].copy_from_slice(&hi_n_len.to_le_bytes());
                self.bytes[3] = idx as u8 + 1;
            }
            TfdFormat::Tfh => {
                let o = TBS_OFFSET + idx * TB_SIZE;
                self.bytes[o..o + 2].copy_from_slice(&len.to_le_bytes());
                self.bytes[o + 2..o + 10].copy_from_slice(&addr.to_le_bytes());
                self.bytes[0..2].copy_from_slice(&(idx as u16 + 1).to_le_bytes());
            }
        }
        Ok(idx)
    }
    /// TB `i`: `(addr, len)` (`iwl_txq_gen1_tfd_tb_get_addr()`/`_len()`).
    #[must_use]
    pub fn tb(&self, i: usize) -> (u64, u16) {
        match self.format {
            TfdFormat::Gen1 => decode_tb_gen1(&self.bytes, i),
            TfdFormat::Tfh => {
                let o = TBS_OFFSET + i * TB_SIZE;
                let len = u16::from_le_bytes([self.bytes[o], self.bytes[o + 1]]);
                let mut a = [0u8; 8];
                a.copy_from_slice(&self.bytes[o + 2..o + 10]);
                (u64::from_le_bytes(a), len)
            }
        }
    }
    /// Bytes of the TFD in use (`iwl_pcie_gen2_update_byte_tbl()`'s
    /// `filled_tfd_size`; the whole TFD on gen1).
    #[must_use]
    pub const fn filled_len(&self) -> usize {
        match self.format {
            TfdFormat::Gen1 => TFD_GEN1_SIZE,
            TfdFormat::Tfh => TBS_OFFSET + self.num_tbs() * TB_SIZE,
        }
    }
}

/// TB `i` of a gen1 TFD image: `(addr, len)`.
#[must_use]
pub fn decode_tb_gen1(tfd: &[u8], i: usize) -> (u64, u16) {
    let o = TBS_GEN1_OFFSET + i * TB_GEN1_SIZE;
    let lo = u32::from_le_bytes([tfd[o], tfd[o + 1], tfd[o + 2], tfd[o + 3]]);
    let hi_n_len = u16::from_le_bytes([tfd[o + 4], tfd[o + 5]]);
    (
        u64::from(lo) | (u64::from(hi_n_len & 0xF) << 32),
        hi_n_len >> 4,
    )
}

/// `iwl_txq_gen1_update_byte_cnt_tbl()`'s entry: the frame's `len`
/// (`tx_cmd->params.len`) plus CRC, delimiter and the cipher's trailer, in
/// dwords rounded up, with the station id in bits 12-15. `None` when the
/// length does not fit 12 bits (Linux `WARN_ON(len > 0xFFF)` and writes
/// nothing).
#[must_use]
pub const fn byte_count_entry_gen1(len: u16, sec_ctl: u8, sta_id: u8) -> Option<u16> {
    let mut n = len as u32 + IWL_TX_CRC_AND_DELIMITER;
    n += match sec_ctl & TX_CMD_SEC_MSK {
        // IEEE80211_CCMP_MIC_LEN; IEEE80211_WEP_IV_LEN + IEEE80211_WEP_ICV_LEN
        TX_CMD_SEC_CCM | TX_CMD_SEC_WEP => 8,
        // IEEE80211_TKIP_ICV_LEN
        TX_CMD_SEC_TKIP => 4,
        _ => 0,
    };
    let n = n.div_ceil(4);
    if n > 0xFFF {
        return None;
    }
    Some(n as u16 | ((sta_id as u16) << 12))
}

/// `iwl_txq_gen1_inval_byte_cnt_tbl()`'s entry for a reclaimed slot.
#[must_use]
pub const fn byte_count_invalid_gen1(sta_id: u8) -> u16 {
    1 | ((sta_id as u16) << 12)
}

/// The gen1 byte-count table entries written for write pointer `ptr`: the
/// entry itself and, for the first [`TFD_QUEUE_SIZE_BC_DUP`], its mirror
/// past [`TFD_QUEUE_SIZE_MAX`].
#[must_use]
pub const fn byte_count_slots_gen1(ptr: u32) -> (u32, Option<u32>) {
    let p = ptr & (TFD_QUEUE_SIZE_MAX - 1);
    if p < TFD_QUEUE_SIZE_BC_DUP {
        (p, Some(TFD_QUEUE_SIZE_MAX + p))
    } else {
        (p, None)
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

    #[test]
    fn gen1_tfd_layout() {
        assert_eq!(
            TBS_GEN1_OFFSET + IWL_NUM_OF_TBS * TB_GEN1_SIZE + 4,
            TFD_GEN1_SIZE
        );
        let mut t = TfdImage::new(TfdFormat::Gen1);
        assert_eq!(t.push_tb(0x9_1234_5678, 20), Ok(0));
        assert_eq!(t.push_tb(0x1000, 0xfff), Ok(1));
        assert_eq!(t.num_tbs(), 2);
        // lo, then hi_n_len = len << 4 | addr[35:32]
        assert_eq!(
            &t.bytes[..10],
            &[0, 0, 0, 2, 0x78, 0x56, 0x34, 0x12, 0x49, 0x01]
        );
        assert_eq!(t.tb(0), (0x9_1234_5678, 20));
        assert_eq!(t.tb(1), (0x1000, 0xfff));
        assert_eq!(t.as_bytes().len(), 128);
        for _ in 2..20 {
            t.push_tb(0, 1).unwrap();
        }
        assert_eq!(t.push_tb(0, 1), Err(TooManyTbs));
        assert!(TfdFormat::Gen1.tb_ok(0xF_FFFF_F000, 0xfff));
        assert!(!TfdFormat::Gen1.tb_ok(0xF_FFFF_F002, 0xfff));
        assert!(!TfdFormat::Gen1.tb_ok(0, 0x1000));
        assert_eq!(TfdFormat::Gen1.doorbell(9, 0x1ff), 0x09ff);
        assert_eq!(TfdFormat::Tfh.doorbell(9, 0x1ff), 0x0009_01ff);
        assert_eq!(TfdFormat::Gen1.ring_bytes(32, 256), 32 * 1024);
        assert_eq!(TfdFormat::Tfh.ring_bytes(32, 256), 8 * 1024);
        assert_eq!(TfdFormat::Gen1.ring_index(200, 32), 200);
        assert_eq!(TfdFormat::Tfh.ring_index(200, 32), 8);
    }

    #[test]
    fn gen1_byte_counts() {
        // 100 + CRC + delimiter = 108 bytes = 27 dwords, station 3.
        assert_eq!(byte_count_entry_gen1(100, 0, 3), Some(0x1b | (3 << 12)));
        // CCM adds the 8-byte MIC.
        assert_eq!(byte_count_entry_gen1(100, TX_CMD_SEC_CCM, 0), Some(29));
        assert_eq!(byte_count_entry_gen1(100, TX_CMD_SEC_TKIP, 0), Some(28));
        assert_eq!(byte_count_entry_gen1(0xFFFF, 0, 0), None);
        assert_eq!(byte_count_invalid_gen1(2), 0x2001);
        assert_eq!(byte_count_slots_gen1(5), (5, Some(261)));
        assert_eq!(byte_count_slots_gen1(64), (64, None));
    }

    proptest! {
        /// A gen1 TB round-trips every 36-bit address and 12-bit length.
        #[test]
        fn gen1_tb_round_trips(addr in 0u64..(1 << 36), len in 0u16..=0xfff, n in 0usize..20) {
            let mut t = TfdImage::new(TfdFormat::Gen1);
            for _ in 0..n {
                t.push_tb(0, 0).unwrap();
            }
            prop_assert_eq!(t.push_tb(addr, len), Ok(n));
            prop_assert_eq!(t.tb(n), (addr, len));
            prop_assert_eq!(t.num_tbs(), n + 1);
            let mut h = TfdImage::new(TfdFormat::Tfh);
            h.push_tb(addr, len).unwrap();
            prop_assert_eq!(h.tb(0), (addr, len));
        }

        /// The gen1 entry is the dword count of the padded frame, station
        /// in the top nibble.
        #[test]
        fn gen1_byte_count_decodes(len in 0u16..0x3FC0, sec in any::<u8>(), sta in 0u8..16) {
            let e = byte_count_entry_gen1(len, sec, sta).unwrap();
            let extra = match sec & 7 { 1 | 2 => 8, 3 => 4, _ => 0 };
            prop_assert_eq!(u32::from(e & 0xfff), (u32::from(len) + 8 + extra).div_ceil(4));
            prop_assert_eq!(e >> 12, u16::from(sta));
        }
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
