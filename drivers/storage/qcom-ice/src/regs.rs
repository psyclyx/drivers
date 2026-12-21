//! Non-secure ICE registers and the common UFSHCI / CQHCI capability
//! layout. The two maps are relative to different mappings.
//!
//! linux: `crypto-qti-ice-regs.h`, `ufshci.h`, `cqhci.h`.

hw::regs! {
    /// The inline engine aperture.
    pub map ICE {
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
    }
}

/// Published non-secure stream errors. Preserve the other mask bits.
pub const ICE_NON_SEC_IRQ_MASK: u32 = 0xdfbf;
/// `ice_low_power_and_optimization_enable()`.
pub const ADVANCED_ENABLE: u32 = 0x0d80_7100;
/// Fuse disabled or either hardware key forced.
pub const RESTRICTED: u32 = 7;

hw::regs! {
    /// The host controller's capability array. Require CAP.CS first.
    pub map HOST {
        /// Capability count, configuration count minus one, table pointer.
        CCAP: u32 = 0x100, unordered;
        /// First crypto capability word. Stride four.
        CRYPTOCAP: u32 = 0x104, unordered;
    }
}
