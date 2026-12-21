//! Wait labels and errors for the integrated WLAN transport.
hw::errors! {
    /// Outstanding operations.
    pub enum Wait{
        /// Target's initial HTC READY.
        Ready=>"HTC READY",
        /// Response to an endpoint connection request.
        Connect(u16)=>"HTC connect {:#x}",
        /// Space on an outgoing engine or flow-control credits.
        Submit(u16)=>"HTC transmit {:#x}",
        /// Command or unsolicited event.
        Wmi(u32)=>"WMI event {:#x}",
        /// Version response to HTT H2T_VER_REQ.
        Version=>"HTT version",
        /// A WMI peer operation awaiting an HTT peer map or unmap.
        Peer(u8)=>"peer table vdev {}",
        /// WDI accelerator operation acknowledgement.
        Offload(u16)=>"HTT WDI operation {}",
        /// Firmware suspend notification.
        Suspend=>"target suspend",
        /// Firmware wakeup notification.
        Resume=>"target resume",
        /// Queue drain.
        Drain=>"copy engines idle",
    }
    /// Caller state and arguments.
    pub enum Invalid{
        /// Lifecycle violation.
        State=>"ath10k state",
        /// Nonzero timeout with no polling interval.
        Timing=>"ath10k poll interval",
        /// The request is still outstanding.
        Pending=>"pending command",
        /// DMA range, size, address width, alignment or alias.
        Memory=>"WLAN DMA layout",
        /// Invalid ring indices or dimensions.
        Ring=>"ring layout",
        /// Wrong engine or endpoint.
        Route=>"HTC service route",
        /// No descriptor, tag or credit available.
        Busy=>"transmit capacity",
        /// Invalid transfer or frame size.
        Frame=>"WLAN transfer",
        /// Insufficient workspace.
        Space=>"WLAN workspace",
        /// Board selector.
        Name=>"board data name",
        /// Firmware container.
        File=>"board data file",
        /// Command or feature arguments.
        Parameter=>"WMI parameter",
        /// WMI encoding failure.
        Wmi(qca_fw::wmi::WmiError)=>"WMI command {:?}",
    }
    /// Firmware or hardware limitations.
    pub enum Unsupported{
        /// A message exceeds available target credits.
        Credits=>"HTC credit size",
        /// Unsupported firmware version.
        Version=>"firmware ABI",
        /// Firmware omits a required service.
        Service(u8)=>"WMI service {}",
        /// No matching board data.
        Board=>"board record",
    }
    /// Device and firmware faults.
    pub enum Fault{
        /// Invalid or regressing CE read pointer.
        Index(u8,u32)=>"CE{} invalid read index {}",
        /// CE still has pending work after reset.
        Pending(u8)=>"CE{} has stale descriptors",
        /// Transfer exceeded the posted range.
        Transfer(u8,u16)=>"CE{} invalid RX length {}",
        /// An interrupt mask failed to latch.
        Mask(u8)=>"CE{} interrupt mask",
        /// Copy engine error status.
        Engine(u8,u32)=>"CE{} error {:#x}",
        /// Invalid HTC format.
        Htc(qca_fw::htc::HtcError)=>"HTC message {:?}",
        /// Unexpected protocol phase, service or endpoint.
        Protocol=>"firmware protocol",
        /// Invalid HTC credits.
        Credits=>"HTC credit report",
        /// Firmware refused connection.
        Connection(u16,u8)=>"service {:#x} rejected, status {}",
        /// Invalid HTT schema, completion or ownership transfer.
        Htt(u8)=>"HTT message {:#x}",
        /// A completion references an unowned MSDU ID.
        Tag(u16)=>"unowned MSDU {}",
        /// A receive indication references an address outside the posted pool.
        Address(u64)=>"unowned HTT receive address {:#x}",
        /// The RX indication arrived before the DMA done bit.
        Incomplete=>"HTT receive buffer incomplete",
        /// Firmware or descriptor reported a corrupt packet.
        Packet=>"HTT RX descriptor",
        /// A WMI command returned nonzero status.
        Rejected(u32,u32)=>"WMI event {:#x} rejected, status {:#x}",
        /// WMI response format.
        Wmi(qca_fw::wmi::WmiError)=>"WMI event {:?}",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Memory);
pub(crate) const FRAME: Error = Error::Invalid(Invalid::Frame);
pub(crate) const PROTOCOL: Error = Error::Device(Fault::Protocol);
pub(crate) fn htc(e: qca_fw::htc::HtcError) -> Error {
    Error::Device(Fault::Htc(e))
}
