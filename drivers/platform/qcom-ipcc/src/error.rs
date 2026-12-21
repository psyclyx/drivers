//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Client or signal out of range.
        Route => "Client or signal out of range",
        /// Invalid IPCC geometry.
        Config => "Invalid IPCC geometry",
        /// Inactive protocol.
        State => "Inactive protocol",
    }
    /// Device faults.
    pub enum Fault {
        /// Unable to select explicit acknowledgment.
        Config => "Unable to select explicit acknowledgment",
        /// Unexpected pending ID.
        Signal(u32) => "Unexpected IPCC ID {:#x}",
    }
}
