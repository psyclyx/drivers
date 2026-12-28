//! Error names.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// The modem gave no channel to this client.
        Client => "Client has no channel",
        /// Channel already open, or not open yet.
        State => "Channel open state",
        /// Record larger than the ring or the caller's buffer.
        Length => "Record length",
        /// Item outside the supplied mapping.
        Memory => "Wrong shared memory mapping",
    }
    /// Unsupported peers.
    pub enum Unsupported {
        /// Unknown map version.
        Version(u32) => "Mailbox version {}",
    }
    /// Device faults.
    pub enum Fault {
        /// SMEM operation failed.
        Memory(hw::Kind) => "SMEM error {:?}",
        /// Wrong cookie, or a channel outside the item.
        Map => "Malformed client map",
        /// Ring index outside the ring or not aligned.
        Index(u32) => "Ring index {:#x}",
        /// Record does not fit in the readable bytes. The ring was emptied.
        Record => "Malformed record",
        /// SMP2P update failed.
        Signal(hw::Kind) => "Signal error {:?}",
    }
}
pub(crate) fn smem(e: qcom_smem::Error) -> Error {
    match e {
        qcom_smem::Error::Gone => Error::Gone,
        qcom_smem::Error::Invalid(qcom_smem::Invalid::Mapping) => Invalid::Memory.into(),
        e => Fault::Memory(e.kind()).into(),
    }
}
pub(crate) fn signal(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Fault::Signal(kind).into(),
    }
}
