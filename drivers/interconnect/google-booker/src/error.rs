//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Wrong Booker ownership state.
        State => "Wrong Booker ownership state",
        /// Invalid physical node aperture.
        Window => "Invalid physical node aperture",
        /// Overlapping node resources.
        Duplicate => "Overlapping node resources",
        /// Unknown node index.
        Index => "Unknown node index",
        /// Snapshot and register bank disagree.
        Pending => "Snapshot and register bank disagree",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Register bank outside the requested domain.
        Domain => "Register bank outside the requested domain",
        /// Invalid configuration node.
        Configuration => "Invalid configuration node",
        /// Logical ID outside the global status bitmap.
        Logical(u16) => "logical ID {} is too large",
        /// Register outside the node interface.
        Register => "Register outside the node interface",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware transport.
        Transport(hw::Kind) => "monitor transport {:?}",
        /// Monitor declined a write.
        Firmware(i32) => "monitor status {}",
        /// Ambiguous logical identifier.
        Duplicate => "Ambiguous logical identifier",
        /// Reporting control did not latch.
        Control(u16) => "control of node {} did not latch",
    }
}
