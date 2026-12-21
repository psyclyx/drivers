//! Booker CI register offsets. linux: bookerci.c, node definitions.
//! These are device-local registers read through two monitor calls.
hw::regs! {
    /// Configuration node.
    pub map CONFIG {
        /// Hardware identity.
        NODE_INFO: u64 = 0x0000, unordered;
        /// Peripheral and component IDs.
        IDS: u64 = 0x0008, array(6, 8), unordered;
        /// Child table descriptor.
        CHILD_INFO: u64 = 0x0080, unordered;
        /// Global capabilities.
        INFO_GLOBAL: u64 = 0x0900, unordered;
        /// Secure access status.
        SECURE_ACCESS: u64 = 0x0980, unordered;
        /// Power-policy interrupt enable.
        PPU_INT_ENABLE: u64 = 0x1c00, unordered;
        /// Power-policy interrupt status.
        PPU_INT_STATUS: u64 = 0x1c08, unordered;
        /// Power request hysteresis.
        PPU_QACTIVE_HYST: u64 = 0x1c10, unordered;
        /// Secure partitioning error.
        MPAM_S_ERR_INT_STATUS: u64 = 0x1c18, unordered;
        /// Non-secure partitioning error.
        MPAM_NS_ERR_INT_STATUS: u64 = 0x1c20, unordered;
        /// Secure error summaries.
        ERRGSR: u64 = 0x3000, array(6, 8), unordered;
        /// Secure fault summaries.
        FAULTGSR: u64 = 0x3080, array(6, 8), unordered;
        /// Non-secure error summaries.
        ERRGSR_NS: u64 = 0x3100, array(6, 8), unordered;
        /// Non-secure fault summaries.
        FAULTGSR_NS: u64 = 0x3180, array(6, 8), unordered;
        /// Affinity.
        ERRDEVAFF: u64 = 0x3fa8, unordered;
        /// Error device architecture.
        ERRDEVARCH: u64 = 0x3fb8, unordered;
        /// Identity.
        ERRIDR: u64 = 0x3fc8, unordered;
        /// Error peripheral and component IDs.
        ERRPIDR: u64 = 0x3fd0, array(6, 8), unordered;
    }
}
hw::regs! {
    /// Node error records, one bank per security state.
    pub map NODE {
        /// Hardware identity.
        INFO: u64 = 0x0000, unordered;
        /// Error features.
        ERRFR: u64 = 0x3000, array(2, 0x100), unordered;
        /// Reporting control.
        ERRCTRL: u64 = 0x3008, array(2, 0x100), unordered;
        /// Error status.
        ERRSTATUS: u64 = 0x3010, array(2, 0x100), unordered;
        /// Error address.
        ERRADDR: u64 = 0x3018, array(2, 0x100), unordered;
        /// Error metadata.
        ERRMISC: u64 = 0x3020, array(2, 0x100), unordered;
        /// Crosspoint metadata.
        XP_ERRMISC: u64 = 0x3028, array(2, 0x100), unordered;
    }
}
hw::regs! {
    /// Fully coherent home node.
    pub map HOME {
        /// Configuration.
        HNF_CFG_CTL: u64 = 0x0a00, unordered;
        /// Address mapping.
        HNF_SAM_CONTROL: u64 = 0x0d00, unordered;
        /// Subordinate node properties.
        HNF_SAM_SN_PROPERTIES: u64 = 0x0d18, unordered;
    }
}
hw::regs! {
    /// I/O home node.
    pub map IO {
        /// Address mapping.
        HNI_SAM_ADDRREGION0_CFG: u64 = 0x0c00, unordered;
    }
}
hw::regs! {
    /// Memory tag extension.
    pub map MEMORY {
        /// Control, base and shutters.
        TAG_ADDR: u64 = 0x0a40, array(4, 8), unordered;
    }
}
hw::regs! {
    /// Request node.
    pub map REQUEST {
        /// Address regions.
        NON_HASH_REGION: u64 = 0x0c00, array(6, 8), unordered;
        /// Non-hashed targets.
        NON_HASH_TARGET: u64 = 0x0d80, array(2, 8), unordered;
        /// Cache group region.
        CACHE_REGION: u64 = 0x0e00, unordered;
        /// Home node count.
        HN_COUNT: u64 = 0x0ea0, unordered;
        /// Home node ID.
        HN_ID: u64 = 0x0f00, unordered;
        /// Address map status.
        RNSAM_STATUS: u64 = 0x1100, unordered;
    }
}
hw::regs! {
    /// Crosspoint.
    pub map CROSSPOINT {
        /// Device port 0, port 1 and east and north mesh connections.
        XP_LINK: u64 = 0x0008, array(4, 8), unordered;
    }
}
/// ERRCTRL_ENABLE_ALL.
pub const ENABLE: u64 = 0x10f;
/// ERRSTATUS_CLEAR_ALL.
pub const CLEAR: u64 = 0xed80_0000;
/// Number of summary registers in a single bank.
pub const COUNT: usize = 6;
