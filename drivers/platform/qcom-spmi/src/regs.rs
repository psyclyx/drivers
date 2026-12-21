//! Five separate v5 resources. linux: drivers/spmi/spmi-pmic-arb.c.
hw::regs! {
    /// Core window.
    pub map CORE {
        /// Hardware version.
        PMIC_ARB_VERSION: u32 = 0x000, unordered;
        /// Peripheral to channel table.
        APID_MAP: u32 = 0x900, array(512, 4), unordered;
    }
}
hw::regs! {
    /// Configuration window.
    pub map CNFG {
        /// Write owner by APID.
        OWNERSHIP_TABLE: u32 = 0x700, array(512, 4), unordered;
    }
}
hw::regs! {
    /// Interrupt window, 16 status words per EE at 64 KiB stride.
    pub map INTR {
        /// Access status bitmap.
        OWNER_ACC_STATUS: u32 = 0x000, array(16, 4), unordered;
    }
}
hw::regs! {
    /// Single channel within chnls or obsrvr.
    pub map CHANNEL {
        /// Command and byte count.
        PMIC_ARB_CMD: u32 = 0x00, unordered;
        /// Completion status.
        PMIC_ARB_STATUS: u32 = 0x08, unordered;
        /// Write bytes zero to three.
        PMIC_ARB_WDATA0: u32 = 0x10, unordered;
        /// Write bytes four to seven.
        PMIC_ARB_WDATA1: u32 = 0x14, unordered;
        /// Read bytes zero to three.
        PMIC_ARB_RDATA0: u32 = 0x18, unordered;
        /// Read bytes four to seven.
        PMIC_ARB_RDATA1: u32 = 0x1c, unordered;
    }
}
hw::regs! {
    /// Interrupt interface in chnls.
    pub map PIC {
        /// Enable peripheral interrupts.
        ACC_ENABLE: u32 = 0x100, unordered;
        /// Pending lines.
        IRQ_STATUS: u32 = 0x104, unordered;
        /// Write one to clear.
        IRQ_CLEAR: u32 = 0x108, unordered;
    }
}
/// PMIC-side register offsets, relative to a peripheral.
pub use spmi::irq as qpnp;
