//! SMFC registers. Linux exynos/smfc/smfc-regs.h and
//! smfc-regs.c, smfc_hwconfigure_start and smfc_hwstatus_okay.

hw::regs! {
    /// Samsung standalone JPEG codec.
    pub map SMFC {
        /// Engine mode, table source, interrupt gate, reset and launch.
        MAIN_CNTL: u32 = 0x000;
        /// Per-source interrupt enable mask.
        INT_EN: u32 = 0x004, unordered;
        /// Hardware timer count.
        TIMER_COUNT: u32 = 0x008, unordered;
        /// Primary completion and error status.
        MAIN_INT_STATUS: u32 = 0x00c, unordered;
        /// Primary JPEG stream address.
        MAIN_BASE: u32 = 0x010, unordered;
        /// Visible width and height, in luma pixels.
        MAIN_IMAGE_SIZE: u32 = 0x014, unordered;
        /// Primary image plane addresses.
        MAIN_IMAGE_BASE: u32 = 0x018, array(3, 12), unordered;
        /// Bytes skipped after each active row.
        MAIN_IMAGE_SO_PLANE: u32 = 0x01c, array(3, 12), unordered;
        /// Initial crop offset within the plane.
        MAIN_IMAGE_PO_PLANE: u32 = 0x020, array(3, 12), unordered;
        /// Primary quantization and Huffman selectors.
        MAIN_TABLE_SELECT: u32 = 0x03c, unordered;
        /// Raw pixel packing and coded sampling.
        MAIN_IMAGE_FORMAT: u32 = 0x040, unordered;
        /// Compressed bytes after encoding or decoder input bursts.
        MAIN_STREAM_SIZE: u32 = 0x044, unordered;
        /// Primary Huffman segment length.
        MAIN_DHT_LEN: u32 = 0x04c, unordered;
        /// Hardware identification.
        IP_VERSION_NUMBER: u32 = 0x064, unordered;
        /// Enable the secondary engine for dual compression.
        SEC_CNTL: u32 = 0x080, unordered;
        /// Secondary completion and error status.
        SEC_INT_STATUS: u32 = 0x084, unordered;
        /// Secondary JPEG stream address.
        SEC_BASE: u32 = 0x088, unordered;
        /// Secondary width and height.
        SEC_IMAGE_SIZE: u32 = 0x08c, unordered;
        /// Secondary plane addresses.
        SEC_IMAGE_BASE: u32 = 0x090, array(3, 12), unordered;
        /// Secondary row skips.
        SEC_IMAGE_SO_PLANE: u32 = 0x094, array(3, 12), unordered;
        /// Secondary initial offsets.
        SEC_IMAGE_PO_PLANE: u32 = 0x098, array(3, 12), unordered;
        /// Secondary quantization and Huffman selectors.
        SEC_TABLE_SELECT: u32 = 0x0b4, unordered;
        /// Secondary pixel packing and coded sampling.
        SEC_IMAGE_FORMAT: u32 = 0x0b8, unordered;
        /// Secondary encoded length in bytes.
        SEC_STREAM_SIZE: u32 = 0x0bc, unordered;
        /// Secondary Huffman segment length.
        SEC_DHT_LEN: u32 = 0x0c4, unordered;
        /// Four 8-bit quantization tables in zigzag order.
        QTBL_BASE: u32 = 0x100, array(64, 4), unordered;
        /// DC0 code lengths.
        HTBL_LUMA_DCLEN: u32 = 0x200, array(4, 4), unordered;
        /// DC0 categories.
        HTBL_LUMA_DCVAL: u32 = 0x210, array(4, 4), unordered;
        /// DC1 code lengths.
        HTBL_CHROMA_DCLEN: u32 = 0x220, array(4, 4), unordered;
        /// DC1 categories.
        HTBL_CHROMA_DCVAL: u32 = 0x230, array(4, 4), unordered;
        /// AC0 code lengths.
        HTBL_LUMA_ACLEN: u32 = 0x240, array(4, 4), unordered;
        /// AC0 symbols.
        HTBL_LUMA_ACVAL: u32 = 0x250, array(43, 4), unordered;
        /// AC1 code lengths.
        HTBL_CHROMA_ACLEN: u32 = 0x300, array(4, 4), unordered;
        /// AC1 symbols.
        HTBL_CHROMA_ACVAL: u32 = 0x310, array(43, 4), unordered;
    }
}

/// Active operation field.
pub const CODECON_MASK: u32 = 3;
/// Encode a baseline stream.
pub const COMPRESS: u32 = 2;
/// Decode a baseline stream.
pub const DECOMPRESS: u32 = 1;
/// Restart interval enabled.
pub const RST_EN: u32 = 4;
/// Restart interval in MCUs.
pub const RST_MASK: u32 = 0xff << 3;
/// Reload the Huffman SRAM from table registers.
pub const HUFFMAN: u32 = 1 << 19;
/// Global interrupt gate.
pub const INTERRUPT: u32 = 1 << 28;
/// Release the engine from software reset.
pub const RELEASE: u32 = 1 << 29;
/// Camera hardware flow control.
pub const HWFC: u32 = 1 << 30;
/// Dual back-to-back compression.
pub const BTB: u32 = 1 << 31;
/// Compressed size interrupt enable.
pub const MAX_COMPRESSED_SIZE: u32 = 1 << 11;
/// Timer interrupt enable for hardware flow control.
pub const TIMER: u32 = 1 << 12;
/// Only successful interrupt status.
pub const DONE: u32 = 2;
/// Main compression uses quantizers 0 and 1.
pub const MAIN_SELECT: u32 = 0xf14;
/// Secondary compression uses quantizers 2 and 3.
pub const SEC_SELECT: u32 = 0xf3e;
/// Color Huffman segment length.
pub const DHT_LEN: u32 = 0x1a2;
/// Gray Huffman segment length.
pub const DHT_GRAY_LEN: u32 = 0xd2;
