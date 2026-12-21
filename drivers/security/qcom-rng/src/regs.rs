//! linux: drivers/char/hw_random/msm_rng.c.
hw::regs! {
    /// MSM random generator.
    pub map PRNG {
        /// FIFO head, read to consume.
        PRNG_DATA_OUT_OFFSET: u32 = 0x000, unordered;
        /// Data availability.
        PRNG_STATUS_OFFSET: u32 = 0x004, unordered;
        /// LFSR configuration on unrestricted parts.
        PRNG_LFSR_CFG_OFFSET: u32 = 0x100, unordered;
        /// Enable on unrestricted parts.
        PRNG_CONFIG_OFFSET: u32 = 0x104, unordered;
    }
}
/// Preserve clock-control high bits.
pub const PRNG_LFSR_CFG_MASK: u32 = 0xffff_0000;
/// Programmed divider.
pub const PRNG_LFSR_CFG_CLOCKS: u32 = 0xdddd;
/// Preserve all fields except the enable.
pub const PRNG_CONFIG_MASK: u32 = 0xffff_fffd;
/// Enable source.
pub const PRNG_HW_ENABLE: u32 = 2;
/// Data available.
pub const PRNG_STATUS_DATA_AVAIL: u32 = 1;
/// Hardware output FIFO depth in 32-bit words.
pub const MAX_HW_FIFO_DEPTH: usize = 16;
