//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Space for a UAUDIO reply.
        Reply => "Space for a UAUDIO reply",
        /// Peer release of disconnected streams.
        Release => "Peer release of disconnected streams",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in current state.
        State => "Operation invalid in current state",
        /// Wrong QRTR service peer.
        Peer => "Wrong QRTR service peer",
        /// Insufficient workspace.
        Space => "Insufficient workspace",
        /// Invalid isochronous endpoint descriptor.
        Endpoint => "Invalid isochronous endpoint descriptor",
        /// Invalid audio streaming descriptor.
        Interface => "Invalid audio streaming descriptor",
        /// Invalid PCM parameters.
        Pcm => "Invalid PCM parameters",
        /// Unrepresentable isochronous service interval.
        Interval => "Unrepresentable isochronous service interval",
        /// Malformed message.
        Wire(qmi::Error) => "QMI message {:?}",
        /// Incorrect message type or ID.
        Message => "Incorrect message type or ID",
        /// Invalid stream token.
        Token => "Invalid stream token",
        /// Invalid IOVA window or page size.
        Window => "Invalid IOVA window or page size",
        /// Unaligned, overlapping or incomplete backing.
        Backing => "Unaligned, overlapping or incomplete backing",
        /// Stream table unavailable.
        Slots => "Stream table unavailable",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported USB audio class protocol.
        Version => "Unsupported USB audio class protocol",
        /// Unsupported audio format.
        Format => "Unsupported audio format",
        /// Unsupported USB speed.
        Speed => "Unsupported USB speed",
    }
    /// Device faults.
    pub enum Fault {
        /// QRTR transport.
        Transport(hw::Kind) => "QRTR {:?}",
        /// Transport returned an impossible length.
        Length => "Transport returned an impossible length",
        /// Mapping failure.
        Map(hw::Kind) => "IOMMU map {:?}",
        /// Unmapping failure.
        Unmap(hw::Kind) => "IOMMU unmap {:?}",
        /// IOMMU invalidation failure.
        Invalidate(hw::Kind) => "IOMMU invalidation {:?}",
        /// Endpoint release failure.
        Host(hw::Kind) => "USB resource release {:?}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Backing);
pub(crate) const WINDOW: Error = Error::Invalid(Invalid::Window);
pub(crate) fn wire(e: qmi::Error) -> Error {
    Error::Invalid(Invalid::Wire(e))
}
pub(crate) fn device(e: impl ipc::BusError, f: fn(hw::Kind) -> Fault) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(f(k)),
    }
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    device(e, Fault::Transport)
}
