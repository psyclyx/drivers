//! TPDM register layout. linux: coresight-tpdm.c.
hw::regs! {
    /// Monitor data sets.
    pub map TPDM {
        /// General purpose control.
        TPDM_GPR_CR: u32 = 0x0, array(160,4), unordered;
        /// Basic count control.
        TPDM_BC_CR: u32 = 0x280, unordered;
        /// Basic count saturation selection.
        TPDM_BC_SATROLL: u32 = 0x284, unordered;
        /// Basic count counter enable set.
        TPDM_BC_CNTENSET: u32 = 0x288, unordered;
        /// Basic count counter enable clear.
        TPDM_BC_CNTENCLR: u32 = 0x28c, unordered;
        /// Basic count interrupt enable set.
        TPDM_BC_INTENSET: u32 = 0x290, unordered;
        /// Basic count interrupt enable clear.
        TPDM_BC_INTENCLR: u32 = 0x294, unordered;
        /// Basic count trigger value low.
        TPDM_BC_TRIG_LO: u32 = 0x298, array(32,4), unordered;
        /// Basic count trigger value high.
        TPDM_BC_TRIG_HI: u32 = 0x318, array(32,4), unordered;
        /// Basic count ganging control.
        TPDM_BC_GANG: u32 = 0x398, unordered;
        /// Basic count overflow threshold.
        TPDM_BC_OVERFLOW: u32 = 0x39c, array(6,4), unordered;
        /// Basic count overflow status.
        TPDM_BC_OVSR: u32 = 0x3c0, unordered;
        /// Basic count counter selection.
        TPDM_BC_SELR: u32 = 0x3c4, unordered;
        /// Basic count current value low.
        TPDM_BC_CNTR_LO: u32 = 0x3c8, unordered;
        /// Basic count current value high.
        TPDM_BC_CNTR_HI: u32 = 0x3cc, unordered;
        /// Basic count capture low.
        TPDM_BC_SHADOW_LO: u32 = 0x3d0, array(32,4), unordered;
        /// Basic count capture high.
        TPDM_BC_SHADOW_HI: u32 = 0x450, array(32,4), unordered;
        /// Basic count software increment.
        TPDM_BC_SWINC: u32 = 0x4d0, unordered;
        /// Basic count mode-specific register.
        TPDM_BC_MSR: u32 = 0x4f0, array(4,4), unordered;
        /// Tenure count control.
        TPDM_TC_CR: u32 = 0x500, unordered;
        /// Tenure count counter enable set.
        TPDM_TC_CNTENSET: u32 = 0x504, unordered;
        /// Tenure count counter enable clear.
        TPDM_TC_CNTENCLR: u32 = 0x508, unordered;
        /// Tenure count interrupt enable set.
        TPDM_TC_INTENSET: u32 = 0x50c, unordered;
        /// Tenure count interrupt enable clear.
        TPDM_TC_INTENCLR: u32 = 0x510, unordered;
        /// Tenure count trigger selector.
        TPDM_TC_TRIG_SEL: u32 = 0x514, array(8,4), unordered;
        /// Tenure count trigger value low.
        TPDM_TC_TRIG_LO: u32 = 0x534, array(8,4), unordered;
        /// Tenure count trigger value high.
        TPDM_TC_TRIG_HI: u32 = 0x554, array(8,4), unordered;
        /// Tenure count general overflow status.
        TPDM_TC_OVSR_GP: u32 = 0x580, unordered;
        /// Tenure count implementation overflow status.
        TPDM_TC_OVSR_IMPL: u32 = 0x584, unordered;
        /// Tenure count counter selection.
        TPDM_TC_SELR: u32 = 0x588, unordered;
        /// Tenure count current value low.
        TPDM_TC_CNTR_LO: u32 = 0x58c, unordered;
        /// Tenure count current value high.
        TPDM_TC_CNTR_HI: u32 = 0x590, unordered;
        /// Tenure count capture low.
        TPDM_TC_SHADOW_LO: u32 = 0x594, array(44,4), unordered;
        /// Tenure count capture high.
        TPDM_TC_SHADOW_HI: u32 = 0x644, array(44,4), unordered;
        /// Tenure count software increment.
        TPDM_TC_SWINC: u32 = 0x700, unordered;
        /// Tenure count mode-specific register.
        TPDM_TC_MSR: u32 = 0x768, array(6,4), unordered;
        /// Discrete signal control.
        TPDM_DSB_CR: u32 = 0x780, unordered;
        /// Discrete signal timestamp insertion.
        TPDM_DSB_TIER: u32 = 0x784, unordered;
        /// Discrete signal pattern.
        TPDM_DSB_TPR: u32 = 0x788, array(8,4), unordered;
        /// Discrete signal pattern mask.
        TPDM_DSB_TPMR: u32 = 0x7a8, array(8,4), unordered;
        /// Discrete signal trigger.
        TPDM_DSB_XPR: u32 = 0x7c8, array(8,4), unordered;
        /// Discrete signal trigger mask.
        TPDM_DSB_XPMR: u32 = 0x7e8, array(8,4), unordered;
        /// Discrete signal edge control.
        TPDM_DSB_EDCR: u32 = 0x808, array(16,4), unordered;
        /// Discrete signal edge control mask.
        TPDM_DSB_EDCMR: u32 = 0x848, array(8,4), unordered;
        /// Discrete signal cycle-accurate channel selection.
        TPDM_DSB_CA_SELECT: u32 = 0x86c, array(8,4), unordered;
        /// Discrete signal mode-specific register.
        TPDM_DSB_MSR: u32 = 0x980, array(32,4), unordered;
        /// Continuous signal control.
        TPDM_CMB_CR: u32 = 0xa00, unordered;
        /// Continuous signal timestamp insertion.
        TPDM_CMB_TIER: u32 = 0xa04, unordered;
        /// Continuous signal pattern.
        TPDM_CMB_TPR: u32 = 0xa08, array(2,4), unordered;
        /// Continuous signal pattern mask.
        TPDM_CMB_TPMR: u32 = 0xa10, array(2,4), unordered;
        /// Continuous signal trigger.
        TPDM_CMB_XPR: u32 = 0xa18, array(2,4), unordered;
        /// Continuous signal trigger mask.
        TPDM_CMB_XPMR: u32 = 0xa20, array(2,4), unordered;
        /// Continuous signal marker.
        TPDM_CMB_MARKR: u32 = 0xa28, unordered;
        /// Continuous signal read selection.
        TPDM_CMB_READCTL: u32 = 0xa70, unordered;
        /// Continuous signal read value.
        TPDM_CMB_READVAL: u32 = 0xa74, unordered;
        /// Continuous signal mode-specific register.
        TPDM_CMB_MSR: u32 = 0xa80, array(128,4), unordered;
    }
}
/// Integrated clock control shares the address of general register 136.
pub const TPDM_CLK_CTRL: hw::Reg<u32> = TPDM_GPR_CR.at(136, 4);
/// Complete monitor and management register map.
pub static MAP: [hw::regmap::RegInfo; TPDM.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(TPDM);
/// Global data set enable.
pub const ENABLE: u32 = 1;
/// Reset counters.
pub const RESET: u32 = 2;
/// Retrieve via the peripheral bus.
pub const APB: u32 = 4;
/// Copy current counters to shadows.
pub const CAPTURE: u32 = 8;
