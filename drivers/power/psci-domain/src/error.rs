//! Controller errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Wrong controller state.
        State => "wrong controller state",
        /// Domains or states that do not fit together.
        Topology => "invalid idle topology",
        /// CPU number out of range, offline, or in the wrong state.
        Cpu(usize) => "invalid CPU {}",
        /// Resume address missing or not wanted.
        Entry => "resume address does not match the state",
    }
    /// Requests outside the capabilities of the firmware.
    pub enum Unsupported {
        /// A state that the format of the firmware has no code for.
        Parameter(u32) => "power state {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// The firmware refused the state, or the call failed.
        Refused(hw::Kind) => "suspend refused {:?}",
    }
}
