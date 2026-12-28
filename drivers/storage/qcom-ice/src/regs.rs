//! Non-secure ICE registers and the common UFSHCI / CQHCI capability
//! layout. The two maps are relative to different mappings.
//!
//! linux: `crypto-qti-ice-regs.h`, `ufshci.h`, `cqhci.h`, and
//! `drivers/soc/qcom/ice.c` for the key manager.

hw::regs! {
    /// The inline engine aperture.
    pub map ICE {
        /// Mode selection. Bit 0 is legacy (raw key) mode.
        ICE_REGS_CONTROL: u32 = 0x0000, unordered;
        /// ICE major, minor and step.
        ICE_REGS_VERSION: u32 = 0x0008, unordered;
        /// Access restrictions on early ICE implementations.
        ICE_REGS_FUSE_SETTING: u32 = 0x0010, unordered;
        /// Non-secure stream fault status.
        ICE_REGS_NON_SEC_IRQ_STTS: u32 = 0x0040, unordered;
        /// One masks the corresponding fault.
        ICE_REGS_NON_SEC_IRQ_MASK: u32 = 0x0044, unordered;
        /// Write ones to clear individual stream faults.
        ICE_REGS_NON_SEC_IRQ_CLR: u32 = 0x0048, unordered;
        /// Built-in self-test progress and result.
        ICE_REGS_BIST_STATUS: u32 = 0x0070, unordered;
        /// Clock and implementation optimisations.
        ICE_REGS_ADVANCED_CONTROL: u32 = 0x1000, unordered;
        /// Per-slot crypto configuration used with wrapped keys.
        LUT_KEYS_CRYPTOCFG_R16: u32 = 0x4040, array(32, 0x80), unordered;
        /// Key manager revision.
        HWKM_IPCAT_VERSION: u32 = 0x8000, unordered;
        /// Key manager control.
        HWKM_TZ_KM_CTL: u32 = 0x9000, unordered;
        /// Key manager self-test result.
        HWKM_TZ_KM_STATUS: u32 = 0x9004, unordered;
        /// Bank 0 interrupt status. Write to clear.
        HWKM_BANK0_BANKN_IRQ_STATUS: u32 = 0xa008, unordered;
        /// Bank 0 access grants, one bit per key slot.
        HWKM_BANK0_BBAC: u32 = 0xd000, array(5, 4), unordered;
    }
}

/// Published non-secure stream errors. Preserve the other mask bits.
pub const ICE_NON_SEC_IRQ_MASK: u32 = 0xdfbf;
/// `ice_low_power_and_optimization_enable()`.
pub const ADVANCED_ENABLE: u32 = 0x0d80_7100;
/// Fuse disabled or either hardware key forced.
pub const RESTRICTED: u32 = 7;
/// `ICE_REGS_CONTROL` bit selecting raw keys.
pub const LEGACY_MODE: u32 = 1;
/// `BANK0_BANKN_IRQ_STATUS` response FIFO clear.
pub const RSP_FIFO_CLEAR: u32 = 8;
/// Grant words in bank 0.
pub const BBAC_WORDS: usize = 5;
/// Entries in the crypto configuration table.
pub const CRYPTOCFG_SLOTS: usize = 32;
/// `QCOM_ICE_LUT_KEYS_CRYPTOCFG_OFFSET`.
pub const CRYPTOCFG_STRIDE: usize = 0x80;

hw::regs! {
    /// The host controller's capability array. Require CAP.CS first.
    pub map HOST {
        /// Capability count, configuration count minus one, table pointer.
        CCAP: u32 = 0x100, unordered;
        /// First crypto capability word. Stride four.
        CRYPTOCAP: u32 = 0x104, unordered;
    }
}
