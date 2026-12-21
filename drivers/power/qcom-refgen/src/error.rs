//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Reference generator not attached.
        State => "Reference generator not attached",
        /// Only binary votes are supported.
        Level(u16) => "Unsupported binary level {}",
    }
    /// Device faults.
    pub enum Fault {
        /// Enable field readback mismatch.
        Readback(usize) => "Readback mismatch at {:#x}",
    }
}
