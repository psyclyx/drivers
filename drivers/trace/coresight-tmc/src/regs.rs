//! TMC registers. linux: coresight-tmc.h.
hw::regs! {
    /// Trace memory, formatter and AXI master.
    pub map TMC {
        /// Buffer capacity in 32-bit words.
        TMC_RSZ: u32 = 0x004, unordered;
        /// State of the formatter and memory interface.
        TMC_STS: u32 = 0x00c, unordered;
        /// Next word in on-chip memory.
        TMC_RRD: u32 = 0x010, unordered;
        /// RAM read pointer.
        TMC_RRP: u32 = 0x014, unordered;
        /// RAM write pointer.
        TMC_RWP: u32 = 0x018, unordered;
        /// Words after trigger.
        TMC_TRG: u32 = 0x01c, unordered;
        /// Capture enable, publishes DMA buffers.
        TMC_CTL: u32 = 0x020;
        /// Circular buffer or hardware FIFO.
        TMC_MODE: u32 = 0x028, unordered;
        /// Peak buffer fill.
        TMC_LBUFLEVEL: u32 = 0x02c, unordered;
        /// Current buffer fill.
        TMC_CBUFLEVEL: u32 = 0x030, unordered;
        /// Buffer watermark.
        TMC_BUFWM: u32 = 0x034, unordered;
        /// High half of read pointer.
        TMC_RRPHI: u32 = 0x038, unordered;
        /// High half of write pointer.
        TMC_RWPHI: u32 = 0x03c, unordered;
        /// AXI transfer attributes.
        TMC_AXICTL: u32 = 0x110, unordered;
        /// Data or table base, low.
        TMC_DBALO: u32 = 0x118, unordered;
        /// Data or table base, high.
        TMC_DBAHI: u32 = 0x11c, unordered;
        /// Formatter flush status.
        TMC_FFSR: u32 = 0x300, unordered;
        /// Formatter and flush control.
        TMC_FFCR: u32 = 0x304, unordered;
        /// Periodic synchronization counter.
        TMC_PSCR: u32 = 0x308, unordered;
    }
}
/// All TMC and shared management registers in one window.
pub static MAP: [hw::regmap::RegInfo; TMC.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(TMC);
/// Buffer has wrapped.
pub const FULL: u32 = 1;
/// Trigger detected.
pub const TRIGGERED: u32 = 2;
/// Stopped and drained.
pub const READY: u32 = 4;
/// AXI memory error.
pub const MEMERR: u32 = 32;
/// Stop after flush.
pub const STOP_ON_FLUSH: u32 = 0x1000;
/// Initiate manual flush.
pub const FLUSHMAN: u32 = 0x40;
/// AXI scatter gather addressing.
pub const SCT_GAT_MODE: u32 = 0x80;
/// AXI attributes except reserved fields.
pub const AXI_MASK: u32 = 0x0fbf;
/// Separate read allocation controls.
pub const ARCACHE: u32 = 0xf_0000;
/// Hardware FIFO mode.
pub const FIFO: u32 = 2;
/// Capture enabled.
pub const CAPT_EN: u32 = 1;
