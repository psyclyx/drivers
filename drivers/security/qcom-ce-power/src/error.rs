//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// No providers configured.
        Empty => "No providers configured",
        /// A separate source gate requires host mode.
        Source => "A separate source gate requires host mode",
        /// Expected a gate or a nonzero operating rate.
        Demand => "Expected a gate or a nonzero operating rate",
        /// Enabled path requires bandwidth.
        Bandwidth => "Enabled path requires bandwidth",
        /// A change is pending.
        Busy => "A change is pending",
        /// Unbalanced client release.
        Owner => "Unbalanced client release",
        /// Consumers still hold this engine.
        Held => "Consumers still hold this engine",
        /// No interrupted operation to resolve.
        Transition => "No interrupted operation to resolve",
        /// Another provider is due.
        Provider => "Another provider is due",
    }
    /// Device faults.
    pub enum Fault {
        /// Clock provider failed.
        Clock(crate::Line,hw::Kind) => "Clock provider failed on {:?} with {:?}",
        /// Interconnect provider failed.
        Path(hw::Kind) => "Interconnect provider failed with {:?}",
    }
}
