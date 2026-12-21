//! Exynos BDU words. linux: exynos-coresight-etm-zuma.c.
hw::regs! {
    /// Bus trace controls.
    pub map MAP {
        /// Enable and shutdown.
        BDU_ENABLE: u32 = 0x00, unordered;
        /// Input bus selection.
        BDU_MUX_CTRL: u32 = 0x04, unordered;
        /// ATB trace ID.
        BDU_ATID: u32 = 0x08, unordered;
        /// First match word.
        BDU_AMATCH0: u32 = 0x10, unordered;
        /// First ignore mask.
        BDU_AMASK0: u32 = 0x14, unordered;
        /// Second match word.
        BDU_AMATCH1: u32 = 0x18, unordered;
        /// Second ignore mask.
        BDU_AMASK1: u32 = 0x1c, unordered;
        /// Match configuration.
        BDU_AMATCH_CTRL: u32 = 0x20, unordered;
    }
}
/// linux: bdu_setup.
pub const MATCH_CONTROL: u32 = 0x550f;
/// linux: bdu_disable, followed by zero.
pub const STOP: u32 = 0x201;
