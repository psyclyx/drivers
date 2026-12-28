//! linux: drivers/devfreq/bimc-bwmon.c MON2 layout and
//! drivers/soc/qcom/dcvs/bwmon.h MON3 layout.
use hw::Reg;
hw::regs! {
    /// Global interrupt concentrator.
    pub map GLOBAL {
        /// Latched port events.
        GLB_INT_STATUS: u32 = 0x100, unordered;
        /// Clear port events.
        GLB_INT_CLR: u32 = 0x108, unordered;
        /// Port interrupt enables.
        GLB_INT_EN: u32 = 0x10c, unordered;
    }
}
hw::regs! {
    /// BIMC sampling monitor.
    pub map MONITOR {
        /// Local status.
        MON_INT_STATUS: u32 = 0x100, unordered;
        /// Local acknowledgment.
        MON_INT_CLR: u32 = 0x108, unordered;
        /// Local enables.
        MON_INT_EN: u32 = 0x10c, unordered;
        /// Master ID mask.
        MON_MASK: u32 = 0x298, unordered;
        /// Master ID match.
        MON_MATCH: u32 = 0x29c, unordered;
        /// Enable and throttle.
        MON2_EN: u32 = 0x2a0, unordered;
        /// Clear counters or all state.
        MON2_CLEAR: u32 = 0x2a4, unordered;
        /// Window length in timer ticks.
        MON2_SW: u32 = 0x2a8, unordered;
        /// Upper threshold.
        MON2_THRES_HI: u32 = 0x2ac, unordered;
        /// Middle threshold.
        MON2_THRES_MED: u32 = 0x2b0, unordered;
        /// Lower threshold.
        MON2_THRES_LO: u32 = 0x2b4, unordered;
        /// Counter operations.
        MON2_ZONE_ACTIONS: u32 = 0x2b8, unordered;
        /// Count thresholds.
        MON2_ZONE_CNT_THRES: u32 = 0x2bc, unordered;
        /// Current byte count.
        MON2_BYTE_CNT: u32 = 0x2d0, unordered;
        /// Current timer.
        MON2_WIN_TIMER: u32 = 0x2d4, unordered;
        /// Four zone counts.
        MON2_ZONE_CNT: u32 = 0x2d8, unordered;
        /// Peak counts.
        MON2_ZONE_MAX: u32 = 0x2e0, array(4, 4), unordered;
    }
}
hw::regs! {
    /// Version 5 sampling monitor. It has no global interrupt bank.
    pub map MONITOR_V5 {
        /// Zone events.
        MON3_INT_STATUS: u32 = 0x00, unordered;
        /// Event acknowledgment. Does not clear itself on every part.
        MON3_INT_CLR: u32 = 0x08, unordered;
        /// Event enables.
        MON3_INT_EN: u32 = 0x0c, unordered;
        /// Enable.
        MON3_EN: u32 = 0x10, unordered;
        /// Clear counters or all state. Does not clear itself on every part.
        MON3_CLEAR: u32 = 0x14, unordered;
        /// Master ID mask.
        MON3_MASK: u32 = 0x18, unordered;
        /// Master ID match.
        MON3_MATCH: u32 = 0x1c, unordered;
        /// Window length in timer ticks.
        MON3_SW: u32 = 0x20, unordered;
        /// Upper threshold.
        MON3_THRES_HI: u32 = 0x24, unordered;
        /// Middle threshold.
        MON3_THRES_MED: u32 = 0x28, unordered;
        /// Lower threshold.
        MON3_THRES_LO: u32 = 0x2c, unordered;
        /// Counter operations.
        MON3_ZONE_ACTIONS: u32 = 0x30, unordered;
        /// Count thresholds.
        MON3_ZONE_CNT_THRES: u32 = 0x34, unordered;
        /// Current byte count.
        MON3_BYTE_CNT: u32 = 0x38, unordered;
        /// Current timer.
        MON3_WIN_TIMER: u32 = 0x3c, unordered;
        /// Four zone counts.
        MON3_ZONE_CNT: u32 = 0x40, unordered;
        /// Peak counts.
        MON3_ZONE_MAX: u32 = 0x44, array(4, 4), unordered;
    }
}
/// Where one monitor version keeps its registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Zone events.
    pub status: Reg<u32>,
    /// Event acknowledgment.
    pub ack: Reg<u32>,
    /// Event enables.
    pub irqs: Reg<u32>,
    /// Bit of the event of zone zero.
    pub shift: u32,
    /// Monitor enable.
    pub enable: Reg<u32>,
    /// Counter clear.
    pub clear: Reg<u32>,
    /// Master ID mask.
    pub mask: Reg<u32>,
    /// Master ID match.
    pub matching: Reg<u32>,
    /// Window length.
    pub window: Reg<u32>,
    /// Upper threshold.
    pub high: Reg<u32>,
    /// Middle threshold.
    pub medium: Reg<u32>,
    /// Lower threshold.
    pub low: Reg<u32>,
    /// Counter operations.
    pub actions: Reg<u32>,
    /// Count thresholds.
    pub limits: Reg<u32>,
    /// Zone counts.
    pub counts: Reg<u32>,
    /// First peak count.
    pub peaks: Reg<u32>,
    /// Longest window in timer ticks.
    pub ticks: u32,
    /// The enable register has a throttle field.
    pub throttle: bool,
    /// Clear registers have to be written back to zero.
    pub sticky: bool,
}
impl Layout {
    /// All zone events.
    pub const fn events(&self) -> u32 {
        15 << self.shift
    }
}
/// `qcom,bwmon4`.
pub static V4: Layout = Layout {
    status: MON_INT_STATUS,
    ack: MON_INT_CLR,
    irqs: MON_INT_EN,
    shift: MON2_INT_STATUS_SHIFT,
    enable: MON2_EN,
    clear: MON2_CLEAR,
    mask: MON_MASK,
    matching: MON_MATCH,
    window: MON2_SW,
    high: MON2_THRES_HI,
    medium: MON2_THRES_MED,
    low: MON2_THRES_LO,
    actions: MON2_ZONE_ACTIONS,
    limits: MON2_ZONE_CNT_THRES,
    counts: MON2_ZONE_CNT,
    peaks: MON2_ZONE_MAX,
    ticks: SAMPLE_WIN_LIM,
    throttle: true,
    sticky: false,
};
/// `qcom,bwmon5`.
pub static V5: Layout = Layout {
    status: MON3_INT_STATUS,
    ack: MON3_INT_CLR,
    irqs: MON3_INT_EN,
    shift: 0,
    enable: MON3_EN,
    clear: MON3_CLEAR,
    mask: MON3_MASK,
    matching: MON3_MATCH,
    window: MON3_SW,
    high: MON3_THRES_HI,
    medium: MON3_THRES_MED,
    low: MON3_THRES_LO,
    actions: MON3_ZONE_ACTIONS,
    limits: MON3_ZONE_CNT_THRES,
    counts: MON3_ZONE_CNT,
    peaks: MON3_ZONE_MAX,
    ticks: SAMPLE_WIN_LIM_V5,
    throttle: false,
    sticky: true,
};
/// Enable counting.
pub const ENABLE_MASK: u32 = 1;
/// Throttle range.
pub const THROTTLE_MASK: u32 = 0x1f;
/// Throttle field.
pub const THROTTLE_SHIFT: u32 = 16;
/// Local zone events.
pub const MON2_INT_STATUS_MASK: u32 = 0xf0;
/// First zone.
pub const MON2_INT_STATUS_SHIFT: u32 = 4;
/// Reset counters.
pub const MON_CLEAR_BIT: u32 = 1;
/// Full reset.
pub const MON_CLEAR_ALL_BIT: u32 = 2;
/// Maximum window ticks.
pub const SAMPLE_WIN_LIM: u32 = 0xff_ffff;
/// linux: icc-bwmon.c gives version 5 a 20-bit window field.
pub const SAMPLE_WIN_LIM_V5: u32 = 0xf_ffff;
/// Increment zones one to three, clear lower counters and ignore zero.
pub const ZONE_ACTIONS: u32 = 0x9525_0901;
