//! Register windows from Linux regs-btsgs.h. All traffic descriptors
//! are local controls. No memory or descriptor ownership changes.
hw::regs! {
    /// IP shaper.
    pub map IP {
        /// Global QoS and urgent controls.
        CON: u32 = 0x000, unordered;
        /// Read timeouts for four virtual channels.
        TIMEOUT_R0: u32 = 0x008, unordered;
        /// Write timeouts for four virtual channels.
        TIMEOUT_W0: u32 = 0x010, unordered;
        /// Read control.
        RCON: u32 = 0x020, unordered;
        /// Read outstanding transactions.
        RBLK_UPPER: u32 = 0x024, unordered;
        /// Read queue full.
        RBLK_UPPER_FULL: u32 = 0x02c, unordered;
        /// Read queue busy.
        RBLK_UPPER_BUSY: u32 = 0x030, unordered;
        /// Read queue maxima.
        RBLK_UPPER_MAX: u32 = 0x034, unordered;
        /// Write control.
        WCON: u32 = 0x040, unordered;
        /// Write outstanding transactions.
        WBLK_UPPER: u32 = 0x044, unordered;
        /// Write queue full.
        WBLK_UPPER_FULL: u32 = 0x04c, unordered;
        /// Write queue busy.
        WBLK_UPPER_BUSY: u32 = 0x050, unordered;
        /// Write queue maxima.
        WBLK_UPPER_MAX: u32 = 0x054, unordered;
    }
}
hw::regs! {
    /// TREX thresholds.
    pub map TREX {
        /// Urgency classes.
        SCI_CTRL: u32 = 0x000, unordered;
        /// Immediate reads.
        TH_IMM_R_0: u32 = 0x010, unordered;
        /// Immediate writes.
        TH_IMM_W_0: u32 = 0x018, unordered;
        /// High reads.
        TH_HIGH_R_0: u32 = 0x020, unordered;
        /// High writes.
        TH_HIGH_W_0: u32 = 0x028, unordered;
    }
}
hw::regs! {
    /// SCI port limits.
    pub map SCI {
        /// Outstanding transactions.
        SCI_MO: u32 = 0x000, unordered;
    }
}
hw::regs! {
    /// Separate core quality of service.
    pub map SCI_QOS {
        /// Core read and write priority.
        CORE_QOS: u32 = 0x000, unordered;
        /// Override enabled.
        CORE_QOS_EN: u32 = 0x004, unordered;
    }
}
hw::regs! {
    /// Memory scheduler.
    pub map SMC {
        /// Queue busy thresholds.
        SMC_SCHEDCTL_BUNDLE_CTRL4: u32 = 0x000, unordered;
    }
}
hw::regs! {
    /// Bus controller.
    pub map BUSC {
        /// Maximum reads.
        QMAX_THRESHOLD_R: u32 = 0x000, unordered;
        /// Maximum writes.
        QMAX_THRESHOLD_W: u32 = 0x004, unordered;
    }
}
hw::regs! {
    /// Internal interconnect.
    pub map INTERNAL {
        /// Virtual channel assignment.
        VC: u32 = 0x000, unordered;
    }
}
/// Enable QoS.
pub const AXQOS_ONOFF: u32 = 1;
/// Override both channel assignments.
pub const AXQOS_BYPASS: u32 = 0x100;
/// Priority shift.
pub const AXQOS_VAL: u32 = 12;
/// Request urgent service.
pub const QURGENT_EN: u32 = 0x0080_0000;
/// Enable external urgent requests.
pub const EX_QURGENT_EN: u32 = 0x80;
/// Enable blocking.
pub const BLOCKING_EN: u32 = 1;
