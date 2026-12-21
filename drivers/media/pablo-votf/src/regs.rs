//! VOTF SFR layout from Samsung `pablo-votf-reg.h`. The controller
//! selects port bases by module. Channel maps below use relative offsets.
use hw::Reg;
/// One complete module including the optional wrapper and packet register.
pub const APERTURE: usize = 0x1_0000;
hw::regs! {
    /// C2COM global control and service area.
    pub map VOTF {
        /// Select an endpoint for state inspection.
        DEBUG: u32 = 0x000, unordered;
        /// Connection state and debug data.
        STATE: u32 = 0x004, unordered;
        /// C2COM receive-valid input.
        RECEIVING: u32 = 0x008, unordered;
        /// C2COM ring clock.
        CLOCK: u32 = 0x00c, unordered;
        /// Enable packet transport.
        RING: u32 = 0x010, unordered;
        /// Local IP address on the ring.
        LOCAL: u32 = 0x014, unordered;
        /// Software reset pulse.
        RESET: u32 = 0x018, unordered;
        /// DMA and core reset preserving APB configuration.
        CORE_RESET: u32 = 0x01c, unordered;
        /// Select set A or B.
        SELECT: u32 = 0x024, unordered;
        /// Immediate or shadowed register updates.
        MODE: u32 = 0x028, unordered;
        /// Revision-specific service ports.
        CHANNELS: u32 = 0x100, array(332,4), unordered;
        /// Optional wrapper reset.
        WRAPPER: u32 = 0xd300, unordered;
        /// C2SERV packet injection.
        PACKET: u32 = 0xffe0, unordered;
    }
}

/// C2SERV writer fields.
pub mod tx {
    hw::regs! {
        /// C2SERV writer relative fields.
        pub map PORT {
            /// Service enable.
            ENABLE: u32 = 0x000, unordered;
            /// Service credit limit.
            LIMIT: u32 = 0x004, unordered;
            /// Destination IP and connection ID.
            DEST: u32 = 0x008, unordered;
            /// Line count in each token.
            LINES: u32 = 0x00c, unordered;
            /// Initiate a flush.
            FLUSH: u32 = 0x010, unordered;
            /// Client busy.
            BUSY: u32 = 0x014, unordered;
            /// Outstanding tokens.
            FULL: u32 = 0x018, unordered;
        }
    }
}
/// C2SERV reader fields.
pub mod rx {
    hw::regs! {
        /// C2SERV reader relative fields.
        pub map PORT {
            /// Service enable.
            ENABLE: u32 = 0x000, unordered;
            /// Lost-connection recovery and flush.
            RECOVERY: u32 = 0x004, unordered;
            /// Reader credit limit.
            LIMIT: u32 = 0x008, unordered;
            /// Token count before the crop.
            CROP_START: u32 = 0x00c, unordered;
            /// Enable token cropping.
            CROP: u32 = 0x010, unordered;
            /// Line count in the initial token.
            FIRST: u32 = 0x014, unordered;
            /// Line count in each token.
            LINES: u32 = 0x018, unordered;
            /// Lines per frame.
            FRAME: u32 = 0x01c, unordered;
            /// Initiate a flush.
            FLUSH: u32 = 0x020, unordered;
            /// Client busy.
            BUSY: u32 = 0x024, unordered;
            /// Lost connection reported.
            LOST: u32 = 0x028, unordered;
        }
    }
}
/// C2AGENT writer fields.
pub mod agent_tx {
    hw::regs! {
        /// C2AGENT writer relative fields.
        pub map PORT {
            /// Service enable.
            ENABLE: u32 = 0x000, unordered;
            /// Service credit limit.
            LIMIT: u32 = 0x004, unordered;
            /// Destination IP and connection ID.
            DEST: u32 = 0x008, unordered;
            /// Signal transfer start.
            START: u32 = 0x00c, unordered;
            /// Signal transfer completion.
            FINISH: u32 = 0x010, unordered;
            /// Initiate a flush.
            FLUSH: u32 = 0x014, unordered;
            /// Bytes per token.
            BYTES: u32 = 0x018, unordered;
            /// Lower occupancy threshold.
            LOW: u32 = 0x01c, unordered;
            /// Upper occupancy threshold.
            HIGH: u32 = 0x020, unordered;
            /// Written byte count.
            WRITTEN: u32 = 0x024, unordered;
            /// Buffer occupancy.
            FULL: u32 = 0x028, unordered;
            /// Client busy.
            BUSY: u32 = 0x02c, unordered;
        }
    }
}
/// C2AGENT reader fields.
pub mod agent_rx {
    hw::regs! {
        /// C2AGENT reader relative fields.
        pub map PORT {
            /// Service enable.
            ENABLE: u32 = 0x000, unordered;
            /// Service credit limit.
            LIMIT: u32 = 0x004, unordered;
            /// Signal transfer start.
            START: u32 = 0x008, unordered;
            /// Signal transfer completion.
            FINISH: u32 = 0x00c, unordered;
            /// Bytes per token.
            BYTES: u32 = 0x010, unordered;
            /// Lower occupancy threshold.
            LOW: u32 = 0x014, unordered;
            /// Upper occupancy threshold.
            HIGH: u32 = 0x018, unordered;
            /// Bytes in one frame.
            FRAME: u32 = 0x01c, unordered;
            /// Consumed byte count.
            READ: u32 = 0x020, unordered;
            /// Token count before the crop.
            CROP_START: u32 = 0x024, unordered;
            /// First token size in bytes.
            FIRST: u32 = 0x028, unordered;
            /// Enable token cropping.
            CROP: u32 = 0x02c, unordered;
            /// Buffer occupancy.
            FULL: u32 = 0x030, unordered;
            /// Client busy.
            BUSY: u32 = 0x034, unordered;
        }
    }
}

/// A single service port. The reader-side APB configuration of the
/// codec uses a separate layout with these same relative offsets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Port(pub Reg<u32>);
impl Port {
    /// Resolve a field from the selected service map.
    #[inline]
    #[must_use]
    pub const fn reg(self, field: Reg<u32>) -> Reg<u32> {
        Reg::new(self.0.offset + field.offset)
    }
}
/// C2SERV reader stride within a contiguous group.
pub const READ_STRIDE: usize = 0x2c;
/// Base of the first large-server reader.
pub const FIRST_READER: Port = Port(Reg::new(0x300));
