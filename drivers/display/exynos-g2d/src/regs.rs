//! Register file and job status from g2d_regs.h, g2d_command.c and g2d_debug.c.
hw::regs! {
    /// Standalone 2D compositor and job manager.
    pub map G2D {
        /// FIFO, core and list reset.
        SOFT_RESET: u32 = 0x000, unordered;
        /// Error enables.
        INTEN: u32 = 0x004, unordered;
        /// Error interrupt state, write one to clear.
        INTC_PEND: u32 = 0x00c, unordered;
        /// Idle at bit zero.
        FIFO_STAT: u32 = 0x010, unordered;
        /// Revision word.
        VERSION_INFO: u32 = 0x014, unordered;
        /// Bus integration options.
        AXI_MODE: u32 = 0x01c, unordered;
        /// Per-list protection mode.
        SECURE_MODE: u32 = 0x030, unordered;
        /// Per-layer protection state.
        SECURE_LAYER: u32 = 0x034, unordered;
        /// Priority and job slot.
        JOB_HEADER: u32 = 0x080, unordered;
        /// Byte address of the DMA command list.
        JOB_BASEADDR: u32 = 0x084, unordered;
        /// Count of eight-byte register pairs.
        JOB_SFRNUM: u32 = 0x088, unordered;
        /// Submit the list with interrupt on completion.
        JOB_PUSH: u32 = 0x08c;
        /// Individual slot kill request.
        JOB_KILL: u32 = 0x090, unordered;
        /// Slot control status.
        JOB_PUSHKILL_STATE: u32 = 0x094, unordered;
        /// Free slots.
        JOB_EMPTYSLOT_NUM: u32 = 0x098, unordered;
        /// Completed job IDs, write one to clear.
        JOB_INT_ID: u32 = 0x09c, unordered;
        /// Per-slot status.
        JOB_STATE: u32 = 0x0a0, array(16,4), unordered;
        /// Legacy direct start.
        BITBLT_START: u32 = 0x100, unordered;
        /// Legacy direct command.
        BITBLT_COMMAND: u32 = 0x104, unordered;
        /// Active layer bitmap.
        LAYER_UPDATE: u32 = 0x108, unordered;
        /// Writeback image controls.
        DESTINATION: u32 = 0x120, array(32,4), unordered;
        /// Traversal order and Z walk.
        TILE_DIRECTION_ORDER: u32 = 0x1a0, unordered;
        /// Work partition in 16-pixel units.
        DST_SPLIT_TILE_IDX: u32 = 0x1a4, unordered;
        /// Lossy mode and block size.
        DST_SBWC_INFO: u32 = 0x1b0, unordered;
        /// Wide or square superblocks.
        DST_AFBC_BLOCK: u32 = 0x1b4, unordered;
        /// Layer register banks starting at bank zero.
        SOURCE: u32 = 0x200, array(384,4), unordered;
        /// Four source YCbCr matrices.
        INPUT_CSC: u32 = 0x2000, array(36,4), unordered;
        /// Destination YCbCr matrix.
        OUTPUT_CSC: u32 = 0x2100, array(9,4), unordered;
        /// Four HDR processing banks.
        HDR: u32 = 0x3000, array(2048,4), unordered;
        /// Four scaler banks.
        FILTER: u32 = 0x6000, array(1024,4), unordered;
        /// Capture job slot and route selector.
        HWFC_CAPTURE_IDX: u32 = 0x8000, unordered;
        /// Encoder progress.
        HWFC_ENCODING_IDX: u32 = 0x8004, unordered;
        /// Per-job access domain.
        JOB_LAYER_SECURE: u32 = 0x9004, array(16,8), unordered;
    }
}

hw::flags! {
    /// Latched error sources.
    pub struct Interrupts(u32) {
        /// Compressed input failed to make progress.
        AFBC=16,"AFBC";
        /// No read response.
        READ=17,"READ";
        /// No write response.
        WRITE=18,"WRITE";
    }
}

/// Error sources unmasked during dispatch.
pub const ERROR_MASK: u32 = 7 << 16;
/// Pending interrupts defined by the hardware.
pub const INTERRUPTS: u32 = ERROR_MASK | 1;
/// Core SFR reset before loading a new list.
pub const CLEAR: u32 = 4;
/// Reset all queues and the transfer engine.
pub const RESET: u32 = 3;
/// Maximum supported simultaneous jobs.
pub const JOBS: usize = 16;
/// Maximum register writes, including padding, in one command list.
pub const PAIRS: usize = 2048;
/// Fixed DMA partition per command list in bytes.
pub const BYTES: usize = PAIRS * 8;
/// Two-bit job manager state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum JobState {
    /// Unused or retired.
    Done = 0,
    /// Queued for dispatch.
    Queued = 1,
    /// Waiting for resume.
    Suspended = 2,
    /// Executing.
    Running = 3,
}
impl JobState {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Done,
            1 => Self::Queued,
            2 => Self::Suspended,
            3 => Self::Running,
            _ => return None,
        })
    }
}
