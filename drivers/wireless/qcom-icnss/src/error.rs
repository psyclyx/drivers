//! Control-plane errors and wait vocabulary.
hw::errors! {
    /// Outstanding control operations.
    pub enum Wait {
        /// Router transmit capacity.
        Send => "QRTR transmit",
        /// Reply matching the QMI service, transaction and operation.
        Reply(u16) => "QMI response {:#x}",
        /// MSA initialization event.
        Memory => "MSA ready indication",
        /// Firmware readiness or a request for host data.
        Firmware => "WLAN firmware ready",
        /// DMS service discovery.
        Dms => "DMS discovery",
        /// Unwind after a power or memory assignment failure.
        Unwind => "ICNSS resource unwind",
    }
    /// Invalid caller state or arguments.
    pub enum Invalid {
        /// Wrong stage.
        State => "ICNSS state",
        /// A submitted transaction is unresolved.
        Pending => "outstanding QMI transaction",
        /// Wrong service or invalid address.
        Peer => "QRTR peer",
        /// Physical carveout or assignment granule.
        Memory => "shared memory range",
        /// Caller-provided matrix of resources.
        Plan => "WLAN power configuration",
        /// A workspace is too small.
        Space => "protocol workspace",
        /// Invalid calibration or board file.
        File => "firmware file",
        /// No matching queued calibration request.
        Calibration => "calibration request",
        /// Invalid MAC.
        Address => "WLAN MAC",
        /// Missing or out-of-range battery measurement.
        Voltage => "WLAN battery sample",
        /// Unbalanced or overflowing wake vote.
        Wake => "WLAN wake references",
        /// Request schema or field out of range.
        Wire(qmi::ServiceError) => "QMI request {:?}",
    }
    /// Unavailable host or firmware capability.
    pub enum Unsupported {
        /// No prior memory grants for a retained firmware session.
        Retained => "unknown retained MSA ownership",
    }
    /// Firmware, transport or resource provider failure.
    pub enum Fault {
        /// Inbound firmware notification transport failed.
        Signal(hw::Kind) => "SMP2P {:?}",
        /// Transport fault.
        Transport(hw::Kind) => "QRTR {:?}",
        /// Datagram size exceeded the supplied buffer.
        Length => "QRTR returned invalid length",
        /// Malformed packet.
        Wire(qmi::ServiceError) => "QMI response {:?}",
        /// Rejected QMI message.
        Rejected(u16,u16) => "QMI {:#x} error {}",
        /// Unexpected reply schema.
        Response => "unexpected QMI response",
        /// Invalid modem-provided address.
        Address => "unusable DMS MAC",
        /// Invalid or overlapping MSA permission requests.
        Regions => "MSA permission ranges",
        /// Physical supply provider error.
        Supply(crate::Rail,hw::Kind) => "WLAN rail {:?} {:?}",
        /// A platform action failed without changing the resource.
        Resource(crate::Resource) => "WLAN resource {:?}",
        /// Burst of calibration requests exceeded queue capacity.
        Overflow => "WLAN calibration queue overflow",
        /// Firmware requested a restart.
        Restart => "firmware restart requested",
        /// Invalid received calibration fragment.
        Fragment => "invalid calibration data segment",
        /// Registration attempted before DMS published a service.
        Discovery => "DMS unavailable",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const RESPONSE: Error = Error::Device(Fault::Response);
pub(crate) fn inbound(e: impl Into<qmi::ServiceError>) -> Error {
    Error::Device(Fault::Wire(e.into()))
}
pub(crate) fn outbound(e: qmi::ServiceError) -> Error {
    Error::Invalid(Invalid::Wire(e))
}
pub(crate) fn transport(error: impl ipc::BusError) -> Error {
    match error.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Error::Device(Fault::Transport(kind)),
    }
}
