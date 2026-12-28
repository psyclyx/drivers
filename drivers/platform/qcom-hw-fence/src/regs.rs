//! The interrupt controller's frames of the fence protocol.
//!
//! linux: `hw_fence_drv_ipc.h`. The mailbox driver uses the same registers
//! in other protocols' frames, which this driver never touches.
hw::regs! {
    /// One client's frame.
    pub map IPCC {
        /// Whether reading [`RECV_ID`] also clears.
        CONFIG: u32 = 0x08, unordered;
        /// Interrupt somebody: receiver in the upper half, signal in the
        /// lower.
        SEND: u32 = 0x0c;
        /// The next signal that waits: sender and signal.
        RECV_ID: u32 = 0x10, unordered;
        /// Let one sender's signal through.
        RECV_SIGNAL_ENABLE: u32 = 0x14, unordered;
    }
}

/// [`CONFIG`]: clear when read.
pub const CLEAR_ON_READ: u32 = 1;
/// [`RECV_ID`]: nothing waits.
pub const NONE: u32 = u32::MAX;
/// `HW_FENCE_IPCC_PROTOCOL_OFFSET_CANOE`.
pub const PROTOCOL_STRIDE: usize = 0xc_0000;
/// `HW_FENCE_IPC_FENCE_PROTOCOL_ID_CANOE`.
pub const PROTOCOL: usize = 4;
/// From one client's frame to the next.
pub const CLIENT_STRIDE: usize = 0x1000;
/// The application processors in this protocol.
pub const APPS: u32 = 3;
/// The SoCCP.
pub const SOCCP: u32 = 24;

/// Where a client's frame is.
#[must_use]
pub const fn frame(client: u32) -> usize {
    PROTOCOL * PROTOCOL_STRIDE + client as usize * CLIENT_STRIDE
}

/// A sender or receiver, and the signal.
#[must_use]
pub const fn route(client: u32, signal: u32) -> u32 {
    client << 16 | signal
}
