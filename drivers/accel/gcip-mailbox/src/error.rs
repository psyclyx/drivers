//! Transport errors. A firmware completion status travels in its packet.
hw::errors! {
    /// Bounded mailbox waits.
    pub enum Wait{
        /// Waiting for a free slot in the command queue.
        Space=>"GCIP command capacity",
        /// Waiting for control or client results.
        Response=>"GCIP firmware reply",
    }
    /// Invalid host inputs or lifecycle transitions.
    pub enum Invalid{
        /// The operation is unavailable in the present state.
        State=>"GCIP mailbox state",
        /// Command or reverse handling remains in progress.
        Busy=>"GCIP transaction outstanding",
        /// No command capacity. Retry after a response or firmware progress.
        Full=>"GCIP command queue full",
        /// All caller-provided command slots are occupied.
        Credit=>"GCIP command credits exhausted",
        /// Sequence space exhausted.
        Exhausted=>"GCIP sequence number exhausted",
        /// Invalid number or stride of entries.
        Capacity=>"GCIP queue or slot capacity",
        /// Invalid policy or polling cadence.
        Config=>"GCIP configuration",
        /// DMA mapping was unaligned, inaccessible or too small.
        Mapping=>"GCIP DMA mapping",
        /// A caller buffer is too small.
        Space=>"GCIP output storage",
        /// Unexpected identity or opcode.
        Identity=>"GCIP transaction identity",
        /// Malformed command.
        Command(gcip::Error)=>"GCIP command {:?}",
    }
    /// Incompatible channel or hardware.
    pub enum Unsupported{
        /// The command does not belong to this kind of port.
        Port=>"GCIP port type",
        /// Requested transport operation is unavailable.
        Operation=>"GCIP operation",
    }
    /// Hardware or firmware failure.
    pub enum Fault{
        /// Expected reset, enable or descriptor readback did not match.
        Readback(u32)=>"GCIP mailbox readback {:#x}",
        /// Invalid or impossible device queue progress.
        Ring=>"GCIP queue cursor",
        /// Unrecognized response identity.
        Response=>"GCIP unexpected reply",
        /// Malformed firmware-supplied data.
        Data(gcip::Error)=>"GCIP firmware data {:?}",
        /// Firmware reported a failed operation.
        Status(u16)=>"GCIP control status {}",
        /// Firmware changed a CPU-owned consumer cursor.
        Ownership=>"GCIP telemetry consumer changed",
    }
}
