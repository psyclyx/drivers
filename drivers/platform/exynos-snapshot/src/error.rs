//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Missing, repeated or unexpected snapshot region.
        Region => "Missing, repeated or unexpected snapshot region",
        /// Misaligned, overlapping or unrepresentable reservation.
        Address => "Misaligned, overlapping or unrepresentable reservation",
        /// Invalid snapshot or event buffer length.
        Size => "Invalid snapshot or event buffer length",
        /// CPU outside the configured topology.
        Cpu => "CPU outside the configured topology",
        /// Frequency domain outside the event array.
        Domain => "Frequency domain outside the event array",
        /// Invalid context, flag, name or message.
        Record => "Invalid context, flag, name or message",
        /// Operation is out of sequence.
        State => "Operation is out of sequence",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported event log dimensions.
        Layout => "Unsupported event log dimensions",
        /// Last-PC status words overlap the quick-dump pointer.
        Conflict => "Quick dump and lockup notice share a header slot",
        /// Record type disabled by policy.
        Disabled => "Record type disabled by policy",
    }
    /// Device faults.
    pub enum Fault {
        /// Secure monitor transport failure.
        Transport(hw::Kind) => "Monitor transport {:?}",
        /// Unexpected monitor result or rejected EL3 notice.
        Status(u64) => "Monitor returned {:#x}",
        /// A lockup status word or outstanding callback record changed.
        Changed => "Unstable snapshot record",
        /// Invalid retained snapshot header.
        Header => "Invalid retained snapshot header",
        /// Interconnect record area is full.
        Full => "Interconnect record area is full",
        /// Invalid generic kernel information block.
        Info => "Invalid generic kernel information block",
    }
}
