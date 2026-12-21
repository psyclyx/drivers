//! CI-700 offsets. linux: arm-cmn.c, CMN_CFGM_*, CMN_DTM_* and
//! CMN_DT_*. All are register-only accesses. Node frames repeat in
//! discovery order with offsets supplied by CHILD_INFO.
hw::regs! {
    /// Offsets relative to each node. DTM n adds n × 0x200.
    pub map MAP {
        /// Hardware class and node IDs.
        NODE_INFO: u64 = 0x0000, unordered;
        /// Low and high product number.
        CFGM_PERIPH_ID_01: u64 = 0x0008, unordered;
        /// Product revision.
        CFGM_PERIPH_ID_23: u32 = 0x0010, unordered;
        /// Number of children and table offset.
        CHILD_INFO: u64 = 0x0080, unordered;
        /// Child pointer at the advertised offset.
        CHILD_PTR: u64 = 0x0000, unordered;
        /// DTM fanout and data and response channels.
        CFGM_INFO_GLOBAL: u64 = 0x0900, unordered;
        /// Request and snoop channels.
        CFGM_INFO_GLOBAL_1: u64 = 0x0908, unordered;
        /// Port connectivity for ports zero and one.
        MXP_CONNECT_INFO: u32 = 0x0008, array(2, 8), unordered;
        /// CI-700 ports two to five.
        MXP_CONNECT_INFO_P2: u32 = 0x0028, array(4, 8), unordered;
        /// Parent DTC domain.
        DTM_UNIT_INFO: u32 = 0x0910, unordered;
        /// Debug and trace control.
        DT_DTC_CTL: u32 = 0x0a00, unordered;
        /// Four event selectors.
        PMU_EVENT_SEL: u32 = 0x2000, array(2, 8), unordered;
        /// Occupancy filter.
        PMU_EVENT_SEL_HI: u32 = 0x2004, array(2, 8), unordered;
        /// Watchpoint matches.
        DTM_WP_CONFIG: u32 = 0x21a0, array(4, 0x18), unordered;
        /// Flit comparator value.
        DTM_WP_VAL: u64 = 0x21a8, array(4, 0x18), unordered;
        /// Flit mask.
        DTM_WP_MASK: u64 = 0x21b0, array(4, 0x18), unordered;
        /// Local inputs and global pairings.
        DTM_PMU_CONFIG: u64 = 0x2210, unordered;
        /// Four local counters.
        DTM_PMEVCNT: u64 = 0x2220, unordered;
        /// Global event counters in spaced pairs.
        DT_PMEVCNT: u32 = 0x2000, array(4, 0x10), unordered;
        /// Global cycle counter.
        DT_PMCCNTR: u64 = 0x2040, unordered;
        /// Global PMU control.
        DT_PMCR: u32 = 0x2100, unordered;
        /// Global overflow status.
        DT_PMOVSR: u32 = 0x2118, unordered;
        /// Overflow acknowledgement.
        DT_PMOVSR_CLR: u32 = 0x2120, unordered;
    }
}
/// Enable debug and trace.
pub const DT_EN: u32 = 1;
/// Enable performance monitoring.
pub const PMU_EN: u32 = 1;
/// Enable overflow reporting.
pub const OVFL_INTR_EN: u32 = 0x40;
/// All events plus cycle overflow.
pub const OVERFLOWS: u32 = 0x1ff;
/// Global counter half period.
pub const COUNTER_INIT: u32 = 0x8000_0000;
/// Child outside the aperture.
pub const CHILD_NODE_EXTERNAL: u32 = 0x8000_0000;
/// Child frame offset.
pub const CHILD_NODE_ADDR: u32 = 0x3fff_ffff;
/// Forty-bit cycle counter half period.
pub const CC_INIT: u64 = 0x80_0000_0000;
/// Peripheral ID for CI-700.
pub const PART_CI700: u16 = 0x43a;
/// Size of one DTM register set.
pub const DTM_OFFSET: u32 = 0x200;
/// Register separation between watchpoints.
pub const WP_STRIDE: usize = 0x18;
/// Number of global domains addressable by DTM_UNIT_INFO.
pub const DOMAINS: usize = 4;
/// Address of one of the eight global event counters.
pub(crate) const fn global(base: u32, n: u8) -> hw::Reg<u32> {
    DT_PMEVCNT
        .at(base as usize, 1)
        .at(n as usize / 2, 16)
        .at(n as usize % 2, 4)
}
/// Read a presence-bearing control or identification register.
#[inline]
pub(crate) fn read(m: &impl hw::Mmio, r: hw::Reg<u32>) -> crate::Result<u32> {
    match m.read(r) {
        u32::MAX => Err(crate::Error::Gone),
        v => Ok(v),
    }
}
/// Read discovery metadata. Counters use a separate presence check.
#[inline]
pub(crate) fn info(m: &impl hw::Mmio, r: hw::Reg<u64>) -> crate::Result<u64> {
    match m.read(r) {
        u64::MAX => Err(crate::Error::Gone),
        v => Ok(v),
    }
}
