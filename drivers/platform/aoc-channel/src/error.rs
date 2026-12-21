//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Space for channel open.
        Open => "Space for channel open",
        /// Space for channel close.
        Close => "Space for channel close",
        /// Pending flow controls.
        Control => "Pending flow controls",
        /// Suspend or resume notification.
        Power => "Suspend or resume notification",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in this state.
        State => "Operation invalid in this state",
        /// Channel or controller still in use.
        Busy => "Channel or controller still in use",
        /// Invalid packet storage.
        Storage => "Invalid packet storage",
        /// Invalid channel flow thresholds.
        Flow => "Invalid channel flow thresholds",
        /// Channel index outside table.
        Slot => "Channel index outside table",
        /// Invalid or closed channel identifier.
        Id => "Invalid or closed channel identifier",
        /// Channel identifier space exhausted.
        Exhausted => "Channel identifier space exhausted",
        /// Message exceeds slot or destination.
        Length => "Message exceeds slot or destination",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Shared memory doorbell unavailable.
        Doorbell => "Shared memory doorbell unavailable",
    }
    /// Device faults.
    pub enum Fault {
        /// Invalid AoC channel packet length.
        Length(usize) => "Invalid packet length {}",
        /// Invalid control operation.
        Control(u32) => "Invalid control operation {}",
        /// Invalid service or channel header.
        Envelope => "Invalid service or channel header",
        /// Packets dropped from channel.
        Loss(u32) => "{} dropped channel packets",
        /// AoC queue transport failed.
        Transport(hw::Kind) => "Transport fault {:?}",
    }
}

pub(crate) const STORAGE: Error = Error::Invalid(Invalid::Storage);
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const LENGTH: Error = Error::Invalid(Invalid::Length);
pub(crate) const ID: Error = Error::Invalid(Invalid::Id);
pub(crate) const SLOT: Error = Error::Invalid(Invalid::Slot);
pub(crate) const ENVELOPE: Error = Error::Device(Fault::Envelope);
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
