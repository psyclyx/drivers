//! The register image, consecutive 64-bit words from offset zero.
//! linux: uetm_store_config.
hw::regs! {
    /// All words of the largest monitor. What a word means depends on the
    /// kind, see [`crate::Program::words`].
    pub map MAP {
        /// One word of the image.
        IMAGE: u64 = 0x0, array(54, 8), unordered;
    }
}
