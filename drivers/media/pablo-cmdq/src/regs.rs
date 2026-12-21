//! Samsung `pablo-hw-reg-gdc-v1011.h` and `is-sfr-mcsc-v11_0.h`
//! common interface. Only queue enable and submission can publish
//! DMA. The IP-specific registers live in the client driver.
hw::regs! {
    /// Pablo common control and queue zero.
    pub map COMMON {
        /// Queue dispatch gate.
        CMDQ_ENABLE: u32 = 0x000;
        /// Software reset.
        SW_RESET: u32 = 0x010, unordered;
        /// Request processing clocks during setup.
        IP_PROCESSING: u32 = 0x030, unordered;
        /// Keep the accounting and debug counters clocked.
        DEBUG_CLOCK_ENABLE: u32 = 0x038, unordered;
        /// Automatic interrupt ignore policy.
        AUTO_IGNORE_INTERRUPT_ENABLE: u32 = 0x050, unordered;
        /// Automatic APB ready ignore policy.
        AUTO_IGNORE_PREADY_ENABLE: u32 = 0x054, unordered;
        /// Software-selected frame completion.
        IP_USE_SW_FINISH_COND: u32 = 0x058, unordered;
        /// Completion conditions used when software selection is active.
        SW_FINISH_COND_ENABLE: u32 = 0x05c, unordered;
        /// Conditions marking an invalid frame.
        IP_CORRUPTED_COND_ENABLE: u32 = 0x06c, unordered;
        /// Input and output on-the-fly paths.
        IP_USE_OTF_PATH: u32 = 0x080, unordered;
        /// Synchronize the frame start to the input FIFO.
        IP_USE_CINFIFO_NEW_FRAME_IN: u32 = 0x084, unordered;
        /// C-loader DMA address.
        CMDQ_QUE_CMD_H: u32 = 0x400, unordered;
        /// Frame ID, mode and header count.
        CMDQ_QUE_CMD_M: u32 = 0x404, unordered;
        /// IRQ groups and fast readout index.
        CMDQ_QUE_CMD_L: u32 = 0x408, unordered;
        /// Append one command.
        CMDQ_ADD_TO_QUEUE_0: u32 = 0x40c;
        /// Pop and reload inhibition.
        CMDQ_LOCK: u32 = 0x440, unordered;
        /// Vertical blanking and stop stall controls.
        CMDQ_VHD_CONTROL: u32 = 0x49c, unordered;
        /// Hardware frame count.
        CMDQ_FRAME_COUNTER: u32 = 0x4a8, unordered;
        /// Previous and current frame ID.
        CMDQ_FRAME_ID: u32 = 0x4ac, unordered;
        /// Queue occupancy and cursors.
        CMDQ_QUEUE_0_INFO: u32 = 0x4b0, unordered;
        /// Command engine state.
        CMDQ_DEBUG_STATUS: u32 = 0x4ec, unordered;
        /// Raw command interrupt.
        CMDQ_INT: u32 = 0x4f0, unordered;
        /// Command source enables.
        CMDQ_INT_ENABLE: u32 = 0x4f4, unordered;
        /// Masked command interrupt.
        CMDQ_INT_STATUS: u32 = 0x4f8, unordered;
        /// Command source acknowledge.
        CMDQ_INT_CLEAR: u32 = 0x4fc, unordered;
        /// Enable loading register images from DMA.
        C_LOADER_ENABLE: u32 = 0x500, unordered;
        /// Raw pipeline interrupt.
        INT_REQ_INT0: u32 = 0x800, unordered;
        /// Enable pipeline sources.
        INT_REQ_INT0_ENABLE: u32 = 0x804, unordered;
        /// Masked pipeline interrupt.
        INT_REQ_INT0_STATUS: u32 = 0x808, unordered;
        /// Pipeline acknowledge.
        INT_REQ_INT0_CLEAR: u32 = 0x80c, unordered;
        /// Raw pipeline interrupt.
        INT_REQ_INT1: u32 = 0x810, unordered;
        /// Enable pipeline sources.
        INT_REQ_INT1_ENABLE: u32 = 0x814, unordered;
        /// Masked pipeline interrupt.
        INT_REQ_INT1_STATUS: u32 = 0x818, unordered;
        /// Pipeline acknowledge.
        INT_REQ_INT1_CLEAR: u32 = 0x81c, unordered;
        /// IP major, minor and micro versions.
        IP_VERSION: u32 = 0xf00, unordered;
        /// Shared controller version.
        COMMON_CTRL_VERSION: u32 = 0xf04, unordered;
        /// Local and chain idle state.
        IDLENESS_STATUS: u32 = 0xf0c, unordered;
    }
}

/// Pipeline frame start.
pub const FRAME_START: u32 = 1;
/// Pipeline frame end.
pub const FRAME_END: u32 = 1 << 1;
/// Command group settings have taken effect.
pub const SETTING_DONE: u32 = 1 << 3;
/// Register image loaded.
pub const C_LOADER_END: u32 = 1 << 4;
/// Command queue error.
pub const CMDQ_ERROR: u32 = 1 << 10;
/// Register image load failure.
pub const C_LOADER_ERROR: u32 = 1 << 11;
/// Common fatal conditions, up to and including OTF sequence failure.
pub const ERRORS: u32 = 0x3fff_fc00;
/// Full event groups without the reserved bit, used by MCSC.
pub const ALL_GROUPS: u8 = 0xbf;
/// Pop and reload lock, Linux `_cmdq_lock`.
pub const LOCK: u32 = (1 << 8) | 1;
