//! Registers. linux: coresight-trace-noc.h.
hw::regs! {
    /// All registers the driver knows.
    pub map MAP {
        /// Port enable, packet types and requests.
        CTRL: u32 = 0x008, unordered;
        /// Trace ID of the packets the NoC generates itself.
        XLD: u32 = 0x010, unordered;
        /// Frequency carried by frequency packets.
        FREQVAL: u32 = 0x018, unordered;
        /// Interval of synchronization packets.
        SYNCR: u32 = 0x020, unordered;
    }
}
/// Bytes to map at least.
pub const WINDOW: usize = SYNCR.offset + 4;
/// Pass trace on. linux: TRACE_NOC_CTRL_PORTEN.
pub const PORT_ENABLE: u32 = 1 << 0;
/// Start a flush. linux: TRACE_NOC_CTRL_FLUSHREQ.
pub const FLUSH_REQUEST: u32 = 1 << 1;
/// The flush has completed. linux: TRACE_NOC_CTRL_FLUSHSTATUS.
pub const FLUSH_DONE: u32 = 1 << 2;
/// Value of [`SYNCR`]. linux: trace_noc_enable.
pub const SYNC: u32 = 0xffff;
