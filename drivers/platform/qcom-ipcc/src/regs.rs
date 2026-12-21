//! linux: drivers/soc/qcom/qcom_ipcc.c and drivers/mailbox/qcom-ipcc.c.
//! Only SEND_ID transfers ownership of shared data.
hw::regs! {
    /// Single protocol window.
    pub map IPCC {
        /// Receive acknowledgment mode.
        CONFIG: u32 = 0x08, unordered;
        /// Signal a remote client.
        SEND_ID: u32 = 0x0c;
        /// Next pending client and signal.
        RECV_ID: u32 = 0x10, unordered;
        /// Enable one interrupt.
        RECV_SIGNAL_ENABLE: u32 = 0x14, unordered;
        /// Disable one interrupt.
        RECV_SIGNAL_DISABLE: u32 = 0x18, unordered;
        /// Acknowledge one interrupt.
        RECV_SIGNAL_CLEAR: u32 = 0x1c, unordered;
        /// Clear a client.
        CLIENT_CLEAR: u32 = 0x38, unordered;
    }
}
/// Hardware clears pending state on read when set.
pub const CLEAR_ON_RECV_RD: u32 = 1;
