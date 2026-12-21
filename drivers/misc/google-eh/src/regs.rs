//! eh_regs.h. Only the producer, FIFO enable and command doorbells
//! can make new DMA work visible.
use crate::{Error, Result};
use hw::{Mmio, Reg};
hw::regs! {
    /// Emerald Hill 64-bit register window.
    pub map EH {
        /// Hardware identification.
        HWID: u64 = 0x000, unordered;
        /// Feature bits.
        HWFEATURES: u64 = 0x008, unordered;
        /// Descriptor and command capabilities.
        HWFEATURES2: u64 = 0x010, unordered;
        /// Global reset.
        GCTRL: u64 = 0x030, unordered;
        /// W1C error interrupts.
        INTRP_STS_ERROR: u64 = 0x040, unordered;
        /// Error interrupt mask.
        INTRP_MASK_ERROR: u64 = 0x048, unordered;
        /// Compression interrupts.
        INTRP_STS_CMP: u64 = 0x050, unordered;
        /// Compression mask.
        INTRP_MASK_CMP: u64 = 0x058, unordered;
        /// Decompression interrupts.
        INTRP_STS_DCMP: u64 = 0x060, unordered;
        /// Decompression mask.
        INTRP_MASK_DCMP: u64 = 0x068, unordered;
        /// Error condition and vector.
        ERR_COND: u64 = 0x080, unordered;
        /// Error bus address.
        ERR_ADDR: u64 = 0x088, unordered;
        /// Error command.
        ERR_CMD: u64 = 0x090, unordered;
        /// Error count.
        ERR_CNT: u64 = 0x098, unordered;
        /// Error mask.
        ERR_MSK: u64 = 0x0a0, unordered;
        /// FIFO base and depth exponent.
        CDESC_LOC: u64 = 0x400, unordered;
        /// Producer index with wrap bit.
        CDESC_WRIDX: u64 = 0x408;
        /// Device fetch index.
        CDESC_RDIDX: u64 = 0x410, unordered;
        /// FIFO control and completion index.
        CDESC_CTRL: u64 = 0x418;
        /// Compression interrupt control.
        CINTERP_CTRL: u64 = 0x420, unordered;
        /// Compression interrupt timer.
        CINTERP_TIMER: u64 = 0x428, unordered;
        /// Compressed size and optional hash.
        DCMD_CSIZE: u64 = 0x800, array(8, 64), unordered;
        /// Destination page and status.
        DCMD_DEST: u64 = 0x808, array(8, 64);
        /// Optional result writeback slot.
        DCMD_RES: u64 = 0x810, array(8, 64), unordered;
        /// Compressed source 0.
        DCMD_BUF0: u64 = 0x818, array(8, 64), unordered;
        /// Compressed source 1.
        DCMD_BUF1: u64 = 0x820, array(8, 64), unordered;
        /// Compressed source 2.
        DCMD_BUF2: u64 = 0x828, array(8, 64), unordered;
        /// Compressed source 3.
        DCMD_BUF3: u64 = 0x830, array(8, 64), unordered;
    }
}
/// Reset the compression queue.
pub const FIFO_RESET: u64 = 1 << 16;
/// Compressor is active.
pub const BUSY: u64 = 1 << 17;
/// Enable the compressor.
pub const ENABLED: u64 = 1 << 18;
/// Compression command error.
pub const ERROR: u64 = 1 << 19;
/// Compression queue halted.
pub const HALTED: u64 = 1 << 20;
/// Limit for 3 KiB compressed blocks.
pub const SIZE_LIMIT: u64 = 0x30 << 21;
/// Device owns the operation.
pub const PENDING: u64 = 7 << 1;
/// Write decompression status to memory.
pub const RESULT: u64 = 1 << 63;
/// Byte stride of one command bank.
pub const STRIDE: usize = 64;
pub(crate) fn status(m: &impl Mmio, r: Reg<u64>) -> Result<u64> {
    match m.read(r) {
        u64::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
