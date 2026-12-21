//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// PMU state does not allow this operation.
        State => "PMU state does not allow this operation",
        /// Configuration frame outside the mapped region.
        Aperture => "Configuration frame outside the mapped region",
        /// Insufficient storage for this mesh.
        Capacity => "Insufficient storage for this mesh",
        /// Invalid event selector or filter.
        Event => "Invalid event selector or filter",
        /// No matching source in this mesh.
        Node => "No matching source in this mesh",
        /// Unknown debug and trace controller.
        Domain => "Unknown debug and trace controller",
        /// No counter or compatible filter available.
        Busy => "No counter or compatible filter available",
        /// Stale or unknown measurement.
        Handle => "Stale or unknown measurement",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unexpected Arm peripheral.
        Part(u16) => "Unsupported mesh part {:#x}",
        /// Unrecognized internal node.
        Class(u16) => "Unsupported node type {:#x}",
        /// Port or virtual channel unavailable.
        Port => "Port or virtual channel unavailable",
    }
    /// Device faults.
    pub enum Fault {
        /// Malformed or overlapping mesh discovery records.
        Topology => "Malformed or overlapping mesh discovery records",
        /// Another agent has enabled the PMU.
        Owned => "Another agent has enabled the PMU",
        /// PMU enable did not latch.
        Control => "PMU enable did not latch",
    }
}
