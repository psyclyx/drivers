//! linux: drivers/soc/qcom/hwkmregs.h and crypto-qti-ice-regs.h.
hw::regs! {
    /// Key manager master bank two.
    pub map MASTER {
        /// FIFO control.
        QTI_HWKM_MASTER_RG_BANK2_BANKN_CTL: u32 = 0x4000, unordered;
        /// FIFO counts.
        QTI_HWKM_MASTER_RG_BANK2_BANKN_STATUS: u32 = 0x4004, unordered;
        /// Interrupt status and W1C.
        QTI_HWKM_MASTER_RG_BANK2_BANKN_IRQ_STATUS: u32 = 0x4008, unordered;
        /// Interrupt mask.
        QTI_HWKM_MASTER_RG_BANK2_BANKN_IRQ_MASK: u32 = 0x400c, unordered;
        /// Error status and W1C.
        QTI_HWKM_MASTER_RG_BANK2_BANKN_ESR: u32 = 0x4010, unordered;
        /// Command FIFO port.
        QTI_HWKM_MASTER_RG_BANK2_CMD_0: u32 = 0x401c, unordered;
        /// Response FIFO port.
        QTI_HWKM_MASTER_RG_BANK2_RSP_0: u32 = 0x405c, unordered;
    }
}
hw::regs! {
    /// HWKM storage slave, bank zero.
    pub map SLAVE {
        /// Storage mode.
        QTI_HWKM_ICE_RG_TZ_KM_CTL: u32 = 0x1000, unordered;
        /// Power-on self test.
        QTI_HWKM_ICE_RG_TZ_KM_STATUS: u32 = 0x1004, unordered;
        /// Transport key destination.
        QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL: u32 = 0x101c, unordered;
        /// Transport status.
        QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_STATUS: u32 = 0x1020, unordered;
        /// FIFO control.
        QTI_HWKM_ICE_RG_BANK0_BANKN_CTL: u32 = 0x2000, unordered;
        /// FIFO counts.
        QTI_HWKM_ICE_RG_BANK0_BANKN_STATUS: u32 = 0x2004, unordered;
        /// Interrupt status and W1C.
        QTI_HWKM_ICE_RG_BANK0_BANKN_IRQ_STATUS: u32 = 0x2008, unordered;
        /// Interrupt mask.
        QTI_HWKM_ICE_RG_BANK0_BANKN_IRQ_MASK: u32 = 0x200c, unordered;
        /// Error status and W1C.
        QTI_HWKM_ICE_RG_BANK0_BANKN_ESR: u32 = 0x2010, unordered;
        /// Command FIFO port.
        QTI_HWKM_ICE_RG_BANK0_CMD_0: u32 = 0x201c, unordered;
        /// Response FIFO port.
        QTI_HWKM_ICE_RG_BANK0_RSP_0: u32 = 0x205c, unordered;
        /// Nonsecure bank access.
        QTI_HWKM_ICE_RG_BANK0_AC_BANKN_BBAC_0: u32 = 0x5000, array(5, 4), unordered;
    }
}
hw::regs! {
    /// Per-slot words in the separate ICE mapping.
    pub map ICE_LUT {
        /// Slot configuration, no key material.
        ICE_LUT_KEYS_CRYPTOCFG_R_16: u32 = 0x4040, array(65, 0x80), unordered;
    }
}
/// Distance between configuration words.
pub const ICE_LUT_KEYS_CRYPTOCFG_OFFSET: usize = 0x80;
/// Hardware boot command lists, key table clear and both self tests done.
pub const BOOT_READY: u32 = 0x0001_4007;
/// Hardware self test failure flags.
pub const BIST_ERRORS: u32 = 0xa000;
/// CRC enable field in the mode register.
pub const CRC_CHECK_EN: u32 = 1;
/// Read and write enables, standard mode.
pub const STANDARD: u32 = 6;
/// Accept a transport broadcast.
pub const TPKEY_EN: u32 = 1 << 8;
/// Command port enable.
pub const CMD_ENABLE_BIT: u32 = 1;
/// Clear incomplete commands.
pub const CMD_FIFO_CLEAR_BIT: u32 = 1 << 1;
/// Command space count.
pub const CMD_FIFO_AVAILABLE_SPACE_MASK: u32 = 0x0007_c000;
/// Response word count.
pub const RSP_FIFO_AVAILABLE_DATA_MASK: u32 = 0x3e00;
/// Completed transaction.
pub const CMD_DONE_BIT: u32 = 1 << 1;
/// Pending response.
pub const RSP_FIFO_NOT_EMPTY: u32 = 1 << 2;
/// Full response FIFO.
pub const RSP_FIFO_FULL: u32 = 1 << 3;
/// Either FIFO reported an underrun.
pub const UNDERFLOW: u32 = 0x30;
