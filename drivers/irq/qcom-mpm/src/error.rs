//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// VMPM word to latch.
        Request(usize) => "VMPM word {:#x} to latch",
    }
    /// Request errors.
    pub enum Invalid {
        /// Wake input outside the available banks.
        Pin(u8) => "invalid wake pin {}",
        /// MPM ownership state.
        State => "MPM ownership state",
        /// The reported sources are absent from this sleep request.
        Stale => "Stale MPM wake status",
    }
}
