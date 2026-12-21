//! Venus CPU and wrapper registers. Linux `hfi_ar50_lt.c`.
hw::regs! {
    /// AR50 Lite register aperture.
    pub map VIDC {
        /// Acknowledge the ARM-to-host interrupt.
        SOFT_CLR: u32 = 0x000a_001c, unordered;
        /// Ordered host boot handshake.
        CTRL_INIT: u32 = 0x000a_0048;
        /// Initialization, error, idle and collapse flags.
        CTRL_STATUS: u32 = 0x000a_004c, unordered;
        /// Queue table installed.
        QTBL_INFO: u32 = 0x000a_0050, unordered;
        /// Uncached HFI queue table IOVA.
        QTBL_ADDR: u32 = 0x000a_0054, unordered;
        /// Firmware-interface version information.
        VERSION_INFO: u32 = 0x000a_0058, unordered;
        /// System failure reason buffer IOVA.
        SFR_ADDR: u32 = 0x000a_005c, unordered;
        /// Optional debug trace memory map IOVA.
        MMAP_ADDR: u32 = 0x000a_0060, unordered;
        /// Base of firmware shared region.
        UC_REGION_ADDR: u32 = 0x000a_0064, unordered;
        /// Shared region length.
        UC_REGION_SIZE: u32 = 0x000a_0068, unordered;
        /// Host-to-ARM soft interrupts enabled.
        SOFT_EN: u32 = 0x000a_0148, unordered;
        /// Ordered command and queue notification doorbell.
        SOFT_INT: u32 = 0x000a_0150;
        /// Wrapper revision.
        VERSION: u32 = 0x000b_0000, unordered;
        /// Wrapper interrupt sources.
        INTR_STATUS: u32 = 0x000b_000c, unordered;
        /// Wrapper interrupt masks.
        INTR_MASK: u32 = 0x000b_0010, unordered;
        /// CPU WFI state in wrapper status view.
        CPU_STATUS: u32 = 0x000c_0010, unordered;
    }
}

hw::flags! {
    /// Wrapper interrupt sources.
    pub struct Sources(u32) {
        /// Message queue updated or firmware waiting for queue space.
        MESSAGE=2,"WRAPPER_INTR_STATUS_A2H";
        /// Internal codec interrupt, masked at the host.
        CODEC=3,"WRAPPER_INTR_MASK_A2HVCODEC";
        /// Firmware watchdog fired.
        WATCHDOG=4,"WRAPPER_INTR_STATUS_A2HWD";
        /// Idle message.
        IDLE=30,"CTRL_INIT_IDLE_MSG";
    }
}

/// Boot completed.
pub const READY: u32 = 1;
/// Initialization error field.
pub const BOOT_ERROR: u32 = 0xfe;
/// Firmware ready for power collapse.
pub const PC_READY: u32 = 1 << 8;
/// Controller idle.
pub const IDLE: u32 = 1 << 30;
/// Firmware CPU in wait-for-interrupt.
pub const WFI: u32 = 1;
