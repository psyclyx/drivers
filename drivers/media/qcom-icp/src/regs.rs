//! Registers of the control and status window and the watchdog window.
hw::regs! {
    /// Window `icp_csr`. Linux `cam_icp_v2_reg.h`, `cam_icp_v2_1_info` and
    /// `hfi_reg.h`.
    pub map CSR {
        /// General purpose registers of the handshake. Word 1 is
        /// [`FIRMWARE`].
        GENERAL: u32 = 0x020, array(21,4), unordered;
        /// Interrupts for the host.
        IRQ_MASK: u32 = 0x200, unordered;
        /// Interrupts to clear by [`IRQ_COMMAND`].
        IRQ_CLEAR: u32 = 0x204, unordered;
        /// Pending interrupts.
        IRQ_STATUS: u32 = 0x20c, unordered;
        /// Applies the clear register by bit 1.
        IRQ_COMMAND: u32 = 0x210, unordered;
        /// Doorbell of the firmware.
        DOORBELL: u32 = 0x300;
    }
}
hw::regs! {
    /// Window `icp_wd0`.
    pub map WATCHDOG {
        /// Enables the watchdog.
        WD_CONTROL: u32 = 0x008, unordered;
        /// Clears its interrupt.
        WD_CLEAR: u32 = 0x00c, unordered;
    }
}
/// Index into [`GENERAL`]: firmware version.
pub const FIRMWARE: usize = 1;
/// Index: the host asks for initialization.
pub const REQUEST: usize = 2;
/// Index: 1 for success, 2 for failure.
pub const RESPONSE: usize = 3;
/// Index of the first memory register: shared region address and size.
pub const SHARED: usize = 4;
/// Index: queue table.
pub const TABLE: usize = 6;
/// Index: secondary heap address and size.
pub const HEAP: usize = 7;
/// Index: failure reason buffer.
pub const REASON: usize = 10;
/// Index: trace region address and size.
pub const TRACE: usize = 11;
/// Index: both IO regions, address and size each.
pub const IO: usize = 13;
/// Index: uncached region address and size.
pub const UNCACHED: usize = 17;
/// Index: device region address and size.
pub const DEVICE: usize = 19;

/// Watchdog bite of the secure state.
pub const BITE: u32 = 1 << 4;
/// Message queue interrupt.
pub const MESSAGE: u32 = 1 << 2;
