//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid ITMON state.
        State => "Invalid ITMON state",
        /// No such node in this group.
        Node(u8) => "unknown node {}",
        /// Invalid 48-bit address window.
        Window => "Invalid 48-bit address window",
        /// Invalid AXI protocol mask.
        Protocol => "Invalid AXI protocol mask",
        /// Invalid timeout configuration.
        Timeout => "Invalid timeout configuration",
        /// Invalid frozen transaction index.
        Slot => "Invalid frozen transaction index",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Node has no timeout register.
        Timeout => "Node has no timeout register",
        /// Group has no transaction capture memory.
        Freeze => "Group has no transaction capture memory",
    }
    /// Device faults.
    pub enum Fault {
        /// Global controls did not latch.
        Control => "Global controls did not latch",
        /// Node controls did not latch.
        Node(u8) => "controls did not latch for node {}",
    }
}
