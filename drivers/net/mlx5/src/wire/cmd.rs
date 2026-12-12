//! The command queue entry and the mailbox block (`struct
//! mlx5_cmd_layout`, `struct mlx5_cmd_prot_block` in `device.h`;
//! `cmd_queue_entry_bits`, `cmd_if_box_bits` in `mlx5_ifc.h`), the
//! delivery and command status codes (`cmd.c`, `mlx5_ifc.h`), and the
//! arithmetic that spreads a command message over the entry's 16 inline
//! bytes and a chain of 512-byte mailbox blocks (`mlx5_copy_to_msg()`,
//! `mlx5_calc_cmd_blocks()`).

use core::fmt;

/// Byte offsets inside a 64-byte command queue entry.
pub mod entry {
    /// `type`: [`super::TYPE_PCIE_CMD_IF_TRANSPORT`].
    pub const TYPE: usize = 0x00;
    /// `inlen`, big-endian.
    pub const INLEN: usize = 0x04;
    /// `in_ptr`: the first input mailbox block, big-endian.
    pub const IN_PTR: usize = 0x08;
    /// `in[4]`: the first 16 bytes of the input.
    pub const IN: usize = 0x10;
    /// `out[4]`: the first 16 bytes of the output.
    pub const OUT: usize = 0x20;
    /// `out_ptr`: the first output mailbox block.
    pub const OUT_PTR: usize = 0x30;
    /// `outlen`.
    pub const OUTLEN: usize = 0x38;
    /// `token`.
    pub const TOKEN: usize = 0x3c;
    /// `sig`: makes the entry's bytes xor to `0xff`.
    pub const SIG: usize = 0x3d;
    /// `status_own`: delivery status `<< 1`, ownership in bit 0.
    pub const STATUS_OWN: usize = 0x3f;
    /// Bytes of an entry.
    pub const SIZE: usize = 0x40;
}

/// Byte offsets inside a mailbox block.
pub mod block {
    /// `data[512]`.
    pub const DATA: usize = 0x000;
    /// `next`: bus address of the next block, 0 at the end of the chain.
    pub const NEXT: usize = 0x230;
    /// `block_num`: position in the chain.
    pub const BLOCK_NUM: usize = 0x238;
    /// `token`: the entry's token.
    pub const TOKEN: usize = 0x23d;
    /// `ctrl_sig`.
    pub const CTRL_SIG: usize = 0x23e;
    /// `sig`.
    pub const SIG: usize = 0x23f;
    /// Bytes of a block (`sizeof(struct mlx5_cmd_prot_block)`).
    pub const SIZE: usize = 0x240;
    /// Distance and alignment of blocks (Linux's DMA pool aligns to
    /// `roundup_pow_of_two(sizeof(block))`).
    pub const STRIDE: usize = 0x400;
}

/// Bytes of a message carried in the entry itself.
pub const INLINE: usize = 16;
/// Data bytes per mailbox block (`MLX5_CMD_DATA_BLOCK_SIZE`).
pub const BLOCK_DATA: usize = 512;
/// `MLX5_CMD_QUEUE_ENTRY_TYPE_PCIE_CMD_IF_TRANSPORT`.
pub const TYPE_PCIE_CMD_IF_TRANSPORT: u8 = 0x7;
/// `status_own` bit 0: the entry belongs to the firmware (`CMD_OWNER_HW`).
pub const OWNER_HW: u8 = 0x1;

/// Mailbox blocks a message of `len` bytes needs beyond the inline 16
/// (Linux `mlx5_calc_cmd_blocks()`).
#[inline]
#[must_use]
pub const fn blocks_for(len: usize) -> usize {
    len.saturating_sub(INLINE).div_ceil(BLOCK_DATA)
}

/// Where byte `off` of a message lives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Loc {
    /// In the entry's inline area, at this offset.
    Inline(usize),
    /// In mailbox block `index`, at `within` bytes into its data.
    Block {
        /// The block's position in the chain.
        index: usize,
        /// Offset into its `data`.
        within: usize,
    },
}

/// The location of message byte `off` (`mlx5_copy_to_msg()`: 16 bytes
/// inline, then 512 per block).
#[inline]
#[must_use]
pub const fn locate(off: usize) -> Loc {
    if off < INLINE {
        Loc::Inline(off)
    } else {
        Loc::Block {
            index: (off - INLINE) / BLOCK_DATA,
            within: (off - INLINE) % BLOCK_DATA,
        }
    }
}

/// The `sig` byte that makes `bytes` (with `sig` itself zero) xor to
/// `0xff` (Linux `set_signature()`: `~xor8_buf(lay, 0, sizeof(*lay))`).
#[inline]
#[must_use]
pub fn signature(bytes: &[u8]) -> u8 {
    !super::prm::xor8(bytes)
}

/// Delivery status: whether the firmware could read the command at all
/// (`MLX5_CMD_DELIVERY_STAT_*`, `status_own >> 1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Delivery(pub u8);

impl Delivery {
    /// `MLX5_CMD_DELIVERY_STAT_OK`.
    pub const OK: Self = Self(0x0);
    /// `MLX5_CMD_DELIVERY_STAT_SIGNAT_ERR`.
    pub const SIGNAT_ERR: Self = Self(0x1);
    /// `MLX5_CMD_DELIVERY_STAT_TOK_ERR`.
    pub const TOK_ERR: Self = Self(0x2);
    /// `MLX5_CMD_DELIVERY_STAT_BAD_BLK_NUM_ERR`.
    pub const BAD_BLK_NUM_ERR: Self = Self(0x3);
    /// `MLX5_CMD_DELIVERY_STAT_OUT_PTR_ALIGN_ERR`.
    pub const OUT_PTR_ALIGN_ERR: Self = Self(0x4);
    /// `MLX5_CMD_DELIVERY_STAT_IN_PTR_ALIGN_ERR`.
    pub const IN_PTR_ALIGN_ERR: Self = Self(0x5);
    /// `MLX5_CMD_DELIVERY_STAT_FW_ERR`.
    pub const FW_ERR: Self = Self(0x6);
    /// `MLX5_CMD_DELIVERY_STAT_IN_LENGTH_ERR`.
    pub const IN_LENGTH_ERR: Self = Self(0x7);
    /// `MLX5_CMD_DELIVERY_STAT_OUT_LENGTH_ERR`.
    pub const OUT_LENGTH_ERR: Self = Self(0x8);
    /// `MLX5_CMD_DELIVERY_STAT_RES_FLD_NOT_CLR_ERR`.
    pub const RES_FLD_NOT_CLR_ERR: Self = Self(0x9);
    /// `MLX5_CMD_DELIVERY_STAT_CMD_DESCR_ERR`.
    pub const CMD_DESCR_ERR: Self = Self(0x10);

    /// From the entry's `status_own` byte.
    #[inline]
    #[must_use]
    pub const fn from_status_own(b: u8) -> Self {
        Self(b >> 1)
    }

    /// Did the firmware accept the command?
    #[inline]
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }

    /// Linux `deliv_status_to_str()`.
    #[must_use]
    pub const fn describe(self) -> &'static str {
        match self.0 {
            0x0 => "no errors",
            0x1 => "signature error",
            0x2 => "token error",
            0x3 => "bad block number",
            0x4 => "output pointer not aligned to block size",
            0x5 => "input pointer not aligned to block size",
            0x6 => "firmware internal error",
            0x7 => "command input length error",
            0x8 => "command output length error",
            0x9 => "reserved fields not cleared",
            0x10 => "bad command descriptor type",
            _ => "unknown status code",
        }
    }
}

impl fmt::Display for Delivery {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({:#x})", self.describe(), self.0)
    }
}

/// Command status: what the firmware made of the command
/// (`MLX5_CMD_STAT_*`, the output's `status` byte).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CmdStatus(pub u8);

impl CmdStatus {
    /// `MLX5_CMD_STAT_OK`.
    pub const OK: Self = Self(0x0);
    /// `MLX5_CMD_STAT_INT_ERR`.
    pub const INT_ERR: Self = Self(0x1);
    /// `MLX5_CMD_STAT_BAD_OP_ERR`.
    pub const BAD_OP_ERR: Self = Self(0x2);
    /// `MLX5_CMD_STAT_BAD_PARAM_ERR`.
    pub const BAD_PARAM_ERR: Self = Self(0x3);
    /// `MLX5_CMD_STAT_BAD_SYS_STATE_ERR`.
    pub const BAD_SYS_STATE_ERR: Self = Self(0x4);
    /// `MLX5_CMD_STAT_BAD_RES_ERR`.
    pub const BAD_RES_ERR: Self = Self(0x5);
    /// `MLX5_CMD_STAT_RES_BUSY`.
    pub const RES_BUSY: Self = Self(0x6);
    /// `MLX5_CMD_STAT_NOT_READY`.
    pub const NOT_READY: Self = Self(0x7);
    /// `MLX5_CMD_STAT_LIM_ERR`.
    pub const LIM_ERR: Self = Self(0x8);
    /// `MLX5_CMD_STAT_BAD_RES_STATE_ERR`.
    pub const BAD_RES_STATE_ERR: Self = Self(0x9);
    /// `MLX5_CMD_STAT_IX_ERR`.
    pub const IX_ERR: Self = Self(0xa);
    /// `MLX5_CMD_STAT_NO_RES_ERR`.
    pub const NO_RES_ERR: Self = Self(0xf);
    /// `MLX5_CMD_STAT_BAD_QP_STATE_ERR`.
    pub const BAD_QP_STATE_ERR: Self = Self(0x10);
    /// `MLX5_CMD_STAT_BAD_PKT_ERR`.
    pub const BAD_PKT_ERR: Self = Self(0x30);
    /// `MLX5_CMD_STAT_BAD_SIZE_OUTS_CQES_ERR`.
    pub const BAD_SIZE_OUTS_CQES_ERR: Self = Self(0x40);
    /// `MLX5_CMD_STAT_BAD_INP_LEN_ERR`.
    pub const BAD_INP_LEN_ERR: Self = Self(0x50);
    /// `MLX5_CMD_STAT_BAD_OUTP_LEN_ERR`.
    pub const BAD_OUTP_LEN_ERR: Self = Self(0x51);

    /// Is this success?
    #[inline]
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }

    /// Linux `cmd_status_str()`.
    #[must_use]
    pub const fn describe(self) -> &'static str {
        match self.0 {
            0x0 => "OK",
            0x1 => "internal error",
            0x2 => "bad operation",
            0x3 => "bad parameter",
            0x4 => "bad system state",
            0x5 => "bad resource",
            0x6 => "resource busy",
            0x7 => "FW not ready",
            0x8 => "limits exceeded",
            0x9 => "bad resource state",
            0xa => "bad index",
            0xf => "no resources",
            0x50 => "bad input length",
            0x51 => "bad output length",
            0x10 => "bad QP state",
            0x30 => "bad packet (discarded)",
            0x40 => "bad size too many outstanding CQEs",
            _ => "unknown status",
        }
    }
}

impl fmt::Display for CmdStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({:#x})", self.describe(), self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_matches_mlx5_ifc() {
        // cmd_queue_entry_bits: status/ownership in the last byte;
        // cmd_if_box_bits: next_pointer at 0x230, block_number 0x238.
        assert_eq!(entry::STATUS_OWN, 0x3f);
        assert_eq!(block::NEXT, 0x230);
        assert_eq!(block::SIG, block::SIZE - 1);
        assert!(block::STRIDE >= block::SIZE && block::STRIDE.is_power_of_two());
    }

    #[test]
    fn block_counts_match_linux() {
        assert_eq!(blocks_for(0), 0);
        assert_eq!(blocks_for(16), 0);
        assert_eq!(blocks_for(17), 1);
        assert_eq!(blocks_for(16 + 512), 1);
        assert_eq!(blocks_for(0x1010), 8); // QUERY_HCA_CAP output
    }

    #[test]
    fn signature_completes_the_xor() {
        let mut e = [0u8; 64];
        e[0] = 7;
        e[0x3f] = 1;
        e[entry::SIG] = signature(&e);
        assert_eq!(crate::wire::prm::xor8(&e), 0xff);
    }

    proptest! {
        #[test]
        fn every_byte_has_one_home(a in 0usize..20_000, b in 0usize..20_000) {
            prop_assume!(a != b);
            prop_assert_ne!(locate(a), locate(b));
            if let Loc::Block { index, within } = locate(a) {
                prop_assert!(within < BLOCK_DATA);
                prop_assert!(index < blocks_for(a + 1));
            }
        }
    }
}
