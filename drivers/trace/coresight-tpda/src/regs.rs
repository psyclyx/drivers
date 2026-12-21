//! TPDA register offsets. linux: coresight-tpda.c.
hw::regs! {
    /// Aggregator and per-input controls.
    pub map TPDA {
        /// Shared trace control.
        TPDA_CR: u32 = 0x000, unordered;
        /// Input control.
        TPDA_PN_CR: u32 = 0x004, array(32,4), unordered;
        /// Flag packet ID.
        TPDA_FPID_CR: u32 = 0x084, unordered;
        /// Frequency request value.
        TPDA_FREQREQ_VAL: u32 = 0x088, unordered;
        /// Trace synchronization interval.
        TPDA_SYNCR: u32 = 0x08c, unordered;
        /// Per-input flush requests.
        TPDA_FLUSH_CR: u32 = 0x090, unordered;
        /// Flush status.
        TPDA_FLUSH_SR: u32 = 0x094, unordered;
        /// Flush errors.
        TPDA_FLUSH_ERR: u32 = 0x098, unordered;
    }
}
/// Combined management and aggregator registers.
pub static MAP: [hw::regmap::RegInfo; TPDA.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(TPDA);
/// Shared control fields excluding the request bits.
pub const SHARED: u32 = 0x001f_fffc;
/// Configured port fields.
pub const PORT_FIELDS: u32 = 0x01ff;
/// Port enable.
pub const EN: u32 = 1;
/// Request a frequency packet.
pub const FREQ_REQ: u32 = 2;
/// Request a global flush.
pub const GLOBAL_FLUSH: u32 = 1;
