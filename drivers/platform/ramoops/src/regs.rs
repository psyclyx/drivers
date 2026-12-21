//! linux: fs/pstore/ram_core.c, persistent_ram_buffer.
//! CPU-owned retained memory. No header or payload word publishes DMA.
hw::regs! {
    /// One zone relative to its start.
    pub map ZONE {
        /// Signature XOR the format salt.
        SIG: u32=0x0,unordered;
        /// Next insertion point.
        START: u32=0x4,unordered;
        /// Retained bytes, bounded by capacity.
        SIZE: u32=0x8,unordered;
        /// Data, possibly wrapped.
        DATA: u8=0xc,region,unordered;
    }
}
