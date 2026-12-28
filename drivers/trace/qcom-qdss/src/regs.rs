//! QDSS register offsets. linux: coresight-csr.c.
hw::regs! {
    /// Main control registers.
    pub map CSR {
        /// External STM event selectors.
        CSR_STMEXTHWCTRL: u32 = 0x020, array(4,4), unordered;
        /// BAM output block and enable.
        CSR_USBBAMCTRL: u32 = 0x030, unordered;
        /// USB flush period and enable.
        CSR_USBFLSHCTRL: u32 = 0x034, unordered;
        /// Timestamp latch.
        CSR_TIMESTAMPCTRL: u32 = 0x038, unordered;
        /// Trace clock snapshot low.
        CSR_QDSSTIMEVAL0: u32 = 0x044, unordered;
        /// Trace clock snapshot high.
        CSR_QDSSTIMEVAL1: u32 = 0x048, unordered;
        /// Byte counter interval in eight-byte units.
        CSR_BYTECNTVAL: u32 = 0x06c, unordered;
        /// Trace IDs a router accepts, four words for each of two routers.
        /// SM8850 only.
        CSR_ATID: u32 = 0x0f8, array(8,4), unordered;
    }
}
hw::regs! {
    /// Always-on control registers.
    pub map AO {
        /// Timestamp latch.
        AO_TIMESTAMPCTRL: u32 = 0x024, unordered;
        /// Trace clock snapshot low.
        AO_QDSSTIMEVAL0: u32 = 0x030, unordered;
        /// Trace clock snapshot high.
        AO_QDSSTIMEVAL1: u32 = 0x034, unordered;
    }
}
/// Main aperture including the access lock.
pub static MAP: [hw::regmap::RegInfo; CSR.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(CSR);
/// Always-on aperture including the access lock.
pub static AO_MAP: [hw::regmap::RegInfo; AO.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(AO);
/// BAM output enable.
pub const BAM: u32 = 4;
/// Automatic USB flush.
pub const FLUSH: u32 = 2;
/// Flush interval field.
pub const PERIOD: u32 = 0x0003_fffc;
