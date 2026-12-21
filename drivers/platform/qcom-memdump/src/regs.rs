//! linux: memory_dump_v2.c, init_memory_dump. The resource is the
//! parent IMEM window beginning at the table pointer.
hw::regs! {
    /// Firmware table publication.
    pub map MAP {
        /// Physical pointer to the root msm_dump_table.
        TABLE: u64 = 0x00;
        /// Low half of the total size.
        SIZE_LO: u32 = 0x724;
        /// High half of the total size.
        SIZE_HI: u32 = 0x728;
    }
}
/// Minimum extent through both words of MSM_DUMP_TOTAL_SIZE_OFFSET.
pub const WINDOW: usize = SIZE_HI.offset + 4;
