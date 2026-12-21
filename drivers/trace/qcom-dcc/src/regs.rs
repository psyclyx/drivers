//! Qualcomm DCC v2 controls. linux: drivers/soc/qcom/dcc_v2.c.
//! Compact silicon has no transaction timer. Its interrupt enables at
//! 0x30 and status at 0x34 are distinct (original v2 register map).
use hw::Reg;
/// Original v2 layout with eight lists.
pub mod compact {
    hw::regs! {
        /// Control and list registers.
        pub map MAP {
            /// Revision.
            DCC_HW_VERSION: u32 = 0x00, unordered;
            /// Register layout and features.
            DCC_HW_INFO: u32 = 0x04, unordered;
            /// Active transaction and list execution.
            DCC_STATUS: u32 = 0x0c, unordered;
            /// List ownership.
            DCC_LL_LOCK: u32 = 0x1c, array(8,0x80), unordered;
            /// Trigger and sink configuration.
            DCC_LL_CFG: u32 = 0x20, array(8,0x80), unordered;
            /// First descriptor word in SRAM.
            DCC_LL_BASE: u32 = 0x24, array(8,0x80), unordered;
            /// First captured word in SRAM.
            DCC_FD_BASE: u32 = 0x28, array(8,0x80), unordered;
            /// List watchdog.
            DCC_LL_TIMEOUT: u32 = 0x2c, array(8,0x80), unordered;
            /// Per-list interrupt mask.
            DCC_LL_INT_ENABLE: u32 = 0x30, array(8,0x80), unordered;
            /// Per-list events.
            DCC_LL_INT_STATUS: u32 = 0x34, array(8,0x80), unordered;
            /// Software capture strobe.
            DCC_LL_SW_TRIGGER: u32 = 0x44, array(8,0x80), unordered;
            /// Bus transaction faults.
            DCC_LL_BUS_ACCESS_STATUS: u32 = 0x48, array(8,0x80), unordered;
        }
    }
}
/// Extended layout with an explicit list count.
pub mod extended {
    hw::regs! {
        /// Control and list registers.
        pub map MAP {
            /// Revision.
            DCC_HW_VERSION: u32 = 0x00, unordered;
            /// Register layout and features.
            DCC_HW_INFO: u32 = 0x04, unordered;
            /// Number of link lists.
            DCC_LL_NUM_INFO: u32 = 0x10, unordered;
            /// Active transaction and list execution.
            DCC_STATUS: u32 = 0x1c, unordered;
            /// List ownership.
            DCC_LL_LOCK: u32 = 0x2c, array(32,0x80), unordered;
            /// Trigger and sink configuration.
            DCC_LL_CFG: u32 = 0x30, array(32,0x80), unordered;
            /// First descriptor word in SRAM.
            DCC_LL_BASE: u32 = 0x34, array(32,0x80), unordered;
            /// First captured word in SRAM.
            DCC_FD_BASE: u32 = 0x38, array(32,0x80), unordered;
            /// List watchdog.
            DCC_LL_TIMEOUT: u32 = 0x3c, array(32,0x80), unordered;
            /// Bus timeout.
            DCC_TRANS_TIMEOUT: u32 = 0x40, array(32,0x80), unordered;
            /// Per-list interrupt mask.
            DCC_LL_INT_ENABLE: u32 = 0x44, array(32,0x80), unordered;
            /// Per-list events.
            DCC_LL_INT_STATUS: u32 = 0x48, array(32,0x80), unordered;
            /// Software capture strobe.
            DCC_LL_SW_TRIGGER: u32 = 0x58, array(32,0x80), unordered;
            /// Bus transaction faults.
            DCC_LL_BUS_ACCESS_STATUS: u32 = 0x5c, array(32,0x80), unordered;
        }
    }
}

/// Number of bytes between list control blocks.
pub const STRIDE: usize = 0x80;
/// Enable external capture.
pub const TRIGGER: u32 = 1 << 9;
/// Select the CTI input.
pub const CTI: u32 = 1 << 8;
/// Per-list controls in the detected layout.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Registers {
    pub(crate) status: Reg<u32>,
    pub(crate) ll_lock: Reg<u32>,
    pub(crate) ll_cfg: Reg<u32>,
    pub(crate) ll_base: Reg<u32>,
    pub(crate) fd_base: Reg<u32>,
    pub(crate) ll_timeout: Reg<u32>,
    pub(crate) trans_timeout: Option<Reg<u32>>,
    pub(crate) ll_int_enable: Reg<u32>,
    pub(crate) ll_int_status: Reg<u32>,
    pub(crate) ll_sw_trigger: Reg<u32>,
    pub(crate) ll_bus_access_status: Reg<u32>,
}
impl Registers {
    pub(crate) const COMPACT: Self = Self {
        status: compact::DCC_STATUS,
        ll_lock: compact::DCC_LL_LOCK,
        ll_cfg: compact::DCC_LL_CFG,
        ll_base: compact::DCC_LL_BASE,
        fd_base: compact::DCC_FD_BASE,
        ll_timeout: compact::DCC_LL_TIMEOUT,
        trans_timeout: None,
        ll_int_enable: compact::DCC_LL_INT_ENABLE,
        ll_int_status: compact::DCC_LL_INT_STATUS,
        ll_sw_trigger: compact::DCC_LL_SW_TRIGGER,
        ll_bus_access_status: compact::DCC_LL_BUS_ACCESS_STATUS,
    };
    pub(crate) const EXTENDED: Self = Self {
        status: extended::DCC_STATUS,
        ll_lock: extended::DCC_LL_LOCK,
        ll_cfg: extended::DCC_LL_CFG,
        ll_base: extended::DCC_LL_BASE,
        fd_base: extended::DCC_FD_BASE,
        ll_timeout: extended::DCC_LL_TIMEOUT,
        trans_timeout: Some(extended::DCC_TRANS_TIMEOUT),
        ll_int_enable: extended::DCC_LL_INT_ENABLE,
        ll_int_status: extended::DCC_LL_INT_STATUS,
        ll_sw_trigger: extended::DCC_LL_SW_TRIGGER,
        ll_bus_access_status: extended::DCC_LL_BUS_ACCESS_STATUS,
    };
}
/// SRAM is a separate, caller-owned word-addressable aperture.
pub const SRAM: Reg<u32> = Reg::new(0);
