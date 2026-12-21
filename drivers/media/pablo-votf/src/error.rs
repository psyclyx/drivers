//! Driver error vocabulary.
hw::errors! {
    /// Time-limited hardware operations.
    pub enum Wait{
        /// Optional wrapper software reset.
        Wrapper=>"VOTF wrapper reset",
        /// Whole-module reset acknowledgment.
        Reset=>"VOTF software reset",
        /// Empty a writer.
        Writer=>"VOTF writer drain",
        /// Empty a reader.
        Reader=>"VOTF reader drain",
    }
    /// Rejected operation.
    pub enum Invalid{
        /// Wrong lifecycle phase.
        State=>"VOTF state",
        /// Zero polling interval.
        Bound=>"VOTF polling interval",
        /// Empty or oversized module set, or duplicate IP.
        Topology=>"VOTF module set",
        /// Unknown or unaddressable IP.
        Address(u16)=>"VOTF IP {:#x}",
        /// Out-of-range channel or MCSC port.
        Channel(u8)=>"VOTF channel {}",
        /// Conflicting or missing service ownership.
        Route=>"VOTF route ownership",
        /// Already claimed channel or flow-control port.
        Occupied=>"VOTF service in use",
        /// Token size, crop, frame or credit limit outside field bounds.
        Geometry=>"VOTF token geometry",
    }
    /// Missing hardware features.
    pub enum Unsupported{
        /// Server-only operation on an agent or vice versa.
        Module=>"VOTF module feature",
        /// Service uses the other transport unit.
        Unit=>"VOTF token units",
    }
    /// Faults reported while accessing a module.
    pub enum Fault{
        /// A different owner already enabled the endpoint.
        InUse(u16)=>"VOTF IP already running {:#x}",
        /// Configuration did not latch.
        Readback(usize)=>"VOTF register {:#x}",
        /// Ring stopped unexpectedly.
        Ring(u16)=>"VOTF IP offline {:#x}",
        /// Unflushed service remained active.
        Busy(u16)=>"VOTF IP busy {:#x}",
    }
}
