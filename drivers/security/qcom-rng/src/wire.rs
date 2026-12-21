//! linux: msm_rng_enable_hw and msm_rng_direct_read.
use crate::regs::{PRNG_CONFIG_MASK, PRNG_HW_ENABLE, PRNG_LFSR_CFG_CLOCKS, PRNG_LFSR_CFG_MASK};
/// Peak interconnect vote for setup in kB/s.
pub const ENABLE_PEAK: u32 = 30_000;
/// Peak interconnect vote during reads in kB/s.
pub const READ_PEAK: u32 = 300_000;
/// Preserve unrelated configuration.
pub const fn clocks(old: u32) -> u32 {
    (old & PRNG_LFSR_CFG_MASK) | PRNG_LFSR_CFG_CLOCKS
}
/// Enable PRNG without changing other bits.
pub const fn enable(old: u32) -> u32 {
    (old & PRNG_CONFIG_MASK) | PRNG_HW_ENABLE
}
/// Complete 32-bit words in the supplied buffer, in bytes.
pub const fn whole(bytes: usize) -> usize {
    bytes & !3
}
