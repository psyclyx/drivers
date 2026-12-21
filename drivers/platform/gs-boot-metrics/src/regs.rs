//! SRAM words relative to the supplied offset.
//! linux: pixel-boot-metrics.h metrics_header_t.

/// Largest firmware event table in this format.
pub const BOOT_METRICS_MAX: usize = 30;

hw::regs! {
    /// Non-secure boot metrics record.
    pub map METRICS {
        /// Firmware write index.
        INDEX: u32 = 0x00, unordered;
        /// Number of slots.
        MAXIMUM: u32 = 0x04, unordered;
        /// Packed event and timestamp.
        METRIC: u32 = 0x08, array(30,4), unordered;
    }
}
