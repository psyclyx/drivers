//! linux: qnoc-qos.c QOSGEN_MAINCTL_LO, QOSGEN_M_BKE_EN and
//! QOSGEN_M_BKE_HEALTH. Linux upstream icc-rpm.c M_BKE_REG_BASE.
hw::regs! {
    /// BIMC bandwidth and QoS engine.
    pub map BIMC {
        /// Fixed mode enable.
        M_BKE_EN: u32 = 0x300, array(10, 0x4000), unordered;
        /// Health level zero.
        M_BKE_HEALTH_0: u32 = 0x340, array(10, 0x4000), unordered;
        /// Health level one.
        M_BKE_HEALTH_1: u32 = 0x344, array(10, 0x4000), unordered;
        /// Health level two.
        M_BKE_HEALTH_2: u32 = 0x348, array(10, 0x4000), unordered;
        /// Health level three.
        M_BKE_HEALTH_3: u32 = 0x34c, array(10, 0x4000), unordered;
    }
}
hw::regs! {
    /// System NoC QoS generators.
    pub map SYSTEM {
        /// Default priority and urgent forwarding.
        QOSGEN_MAINCTL_LO: u32 = 0x8, array(47, 0x1000), unordered;
    }
}
/// Spacing of BIMC master banks.
pub const BIMC_STRIDE: usize = 0x4000;
/// Spacing of QNoC priority banks.
pub const QNOC_STRIDE: usize = 0x1000;
/// Ordered health register set.
pub const HEALTH: [hw::Reg<u32>; 4] = [
    M_BKE_HEALTH_0,
    M_BKE_HEALTH_1,
    M_BKE_HEALTH_2,
    M_BKE_HEALTH_3,
];
