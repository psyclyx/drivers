//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Remote SMP2P service.
        Peer => "Remote SMP2P service",
    }
    /// Request errors.
    pub enum Invalid {
        /// Missing, duplicate or invalid entry name.
        Name => "Missing, duplicate or invalid entry name",
        /// SMP2P endpoint inactive.
        State => "SMP2P endpoint inactive",
        /// Invalid processor, item IDs or wait bound.
        Config => "Invalid processor, item IDs or wait bound",
        /// Too many entries.
        Count => "Too many entries",
        /// Invalid input or output entry.
        Index => "Invalid input or output entry",
        /// Wrong shared memory mapping.
        Memory => "Wrong shared memory mapping",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown protocol version.
        Version(u8) => "SMP2P version {}",
    }
    /// Device faults.
    pub enum Fault {
        /// SMEM operation failed.
        Memory(hw::Kind) => "SMEM error {:?}",
        /// Wrong magic, processor pair or item size.
        Header => "Wrong magic, processor pair or item size",
        /// Malformed directory, name or entry count.
        Entries => "Malformed directory, name or entry count",
        /// The shared queue peer has not advertised a consumer.
        Offline => "SMQ peer is offline",
        /// Invalid SMQ descriptor, cursor or ownership.
        Queue => "Inconsistent SMQ state",
        /// Incoming and outgoing items overlap.
        Alias => "Incoming and outgoing items overlap",
    }
}
pub(crate) fn smem(e: qcom_smem::Error) -> Error {
    match e {
        qcom_smem::Error::Gone => Error::Gone,
        qcom_smem::Error::Invalid(qcom_smem::Invalid::Mapping) => Error::Invalid(Invalid::Memory),
        _ => Error::Device(Fault::Memory(e.kind())),
    }
}
