//! Descriptor in message RAM. linux: qcom_aoss.c QMP_DESC_*.
//! "Remote" is the always-on processor (ucore), "local" is us (mcore).
hw::regs! {
    /// Message RAM. Only 32-bit accesses work.
    pub map QMP {
        /// [`MAILBOX`].
        MAGIC: u32 = 0x00, unordered;
        /// Protocol version.
        VERSION: u32 = 0x04, unordered;
        /// Optional features.
        FEATURES: u32 = 0x08, unordered;
        /// Link state of the remote side.
        REMOTE_LINK: u32 = 0x0c, unordered;
        /// Our answer to it.
        REMOTE_LINK_ACK: u32 = 0x10, unordered;
        /// Channel state of the remote side.
        REMOTE_CHANNEL: u32 = 0x14, unordered;
        /// Our answer to it.
        REMOTE_CHANNEL_ACK: u32 = 0x18, unordered;
        /// Length of the message area towards us.
        REMOTE_SIZE: u32 = 0x1c, unordered;
        /// Its offset.
        REMOTE_OFFSET: u32 = 0x20, unordered;
        /// Our link state.
        LOCAL_LINK: u32 = 0x24, unordered;
        /// The answer to it.
        LOCAL_LINK_ACK: u32 = 0x28, unordered;
        /// Our channel state.
        LOCAL_CHANNEL: u32 = 0x2c, unordered;
        /// The answer to it.
        LOCAL_CHANNEL_ACK: u32 = 0x30, unordered;
        /// Length of the message area towards the remote side.
        LOCAL_SIZE: u32 = 0x34, unordered;
        /// Its offset.
        LOCAL_OFFSET: u32 = 0x38, unordered;
    }
}
/// linux: QMP_MAGIC.
pub const MAILBOX: u32 = 0x4d41_494c;
/// linux: QMP_STATE_UP.
pub const UP: u32 = 0xffff;
/// linux: QMP_STATE_DOWN.
pub const DOWN: u32 = 0xffff_0000;
/// linux: QMP_VERSION.
pub const PROTOCOL: u32 = 1;
