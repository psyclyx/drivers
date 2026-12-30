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
        /// A receive check failed.
        Packet(Flaw)=>"HTT receive: {}",
        /// A statistics table does not fit the event: its number, where it
        /// would end and how many bytes there are.
        Table(u8,usize,usize)=>"WMI statistics table {} ends at {} of {}",
        /// A WMI command returned nonzero status.
        Rejected(u32,u32)=>"WMI event {:#x} rejected, status {:#x}",
        /// WMI response format.
        Wmi(qca_fw::wmi::WmiError)=>"WMI event {:?}",
    }
}
/// Which receive check failed, and the values that decided it. One per
/// check. Holds no address and no contents.
///
/// [`Flaw::Chained`] through [`Flaw::Unended`] belong to one A-MSDU of an
/// ordered list, which is dropped, see [`crate::htt::Report::Dropped`].
/// The others end the call that found them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flaw {
    /// An ordered MSDU continues in this many further slots.
    Chained(u8),
    /// An MSDU without bytes and without an error. Its attention flags.
    Empty(u32),
    /// The MSDU has more bytes than its slot has room for.
    Long(u16, u16),
    /// The list starts within an A-MSDU. Its attention flags.
    Headless(u32),
    /// The next A-MSDU started before the last MSDU of this one, after so
    /// many.
    Reopened(u16),
    /// The list ended before the last MSDU of this one, after so many.
    Unended(u16),
    /// Bytes left for a descriptor, too few for it.
    Descriptor(usize),
    /// Bytes left for a compact offload header, too few for it.
    Compact(usize),
    /// Bytes left for the PPDU signal section, too few for it.
    Signal(usize),
    /// Error status of a management frame.
    Management(u32),
    /// Payload requested of an MSDU with these attention flags.
    Damaged(u32),
    /// An ordered list for a ring with host reordering.
    Ordered,
    /// More records in a list than posted buffers.
    Crowded(usize, u16),
    /// A frame count for a ring with firmware reordering.
    Sequential,
    /// So many slots for one MSDU.
    Parts(usize),
    /// The payload of so many bytes ended before the last of its slots.
    Unused(u16, usize),
    /// The payload is so many bytes longer than its slots.
    Overlong(usize),
    /// An A-MSDU of a counted indication runs through all posted slots.
    Endless(usize),
    /// First-MSDU flag at the wrong place, after so many MSDUs.
    Misplaced(usize),
    /// An A-MSDU needs so many slots, with fewer left.
    Exhausted(usize, usize),
    /// An MSDU needs so many slots, more than its A-MSDU still had.
    Grown(usize, usize),
    /// So many slots of an A-MSDU were left over.
    Leftover(usize),
}
impl Flaw {
    /// Number of reasons.
    pub const COUNT: usize = 22;
    /// A number below [`Self::COUNT`] for each reason, whatever its values,
    /// in the order of their declaration, for a caller that counts them.
    #[must_use]
    pub const fn index(self) -> usize {
        self.parts().0
    }
    /// The one or two numbers it carries, zero if there is none.
    #[must_use]
    pub const fn values(self) -> [u32; 2] {
        self.parts().1
    }
    const fn parts(self) -> (usize, [u32; 2]) {
        match self {
            Self::Chained(n) => (0, [n as u32, 0]),
            Self::Empty(flags) => (1, [flags, 0]),
            Self::Long(len, room) => (2, [len as u32, room as u32]),
            Self::Headless(flags) => (3, [flags, 0]),
            Self::Reopened(n) => (4, [n as u32, 0]),
            Self::Unended(n) => (5, [n as u32, 0]),
            Self::Descriptor(n) => (6, [n as u32, 0]),
            Self::Compact(n) => (7, [n as u32, 0]),
            Self::Signal(n) => (8, [n as u32, 0]),
            Self::Management(status) => (9, [status, 0]),
            Self::Damaged(flags) => (10, [flags, 0]),
            Self::Ordered => (11, [0; 2]),
            Self::Crowded(n, room) => (12, [n as u32, room as u32]),
            Self::Sequential => (13, [0; 2]),
            Self::Parts(n) => (14, [n as u32, 0]),
            Self::Unused(len, n) => (15, [len as u32, n as u32]),
            Self::Overlong(n) => (16, [n as u32, 0]),
            Self::Endless(n) => (17, [n as u32, 0]),
            Self::Misplaced(n) => (18, [n as u32, 0]),
            Self::Exhausted(n, left) => (19, [n as u32, left as u32]),
            Self::Grown(n, left) => (20, [n as u32, left as u32]),
            Self::Leftover(n) => (21, [n as u32, 0]),
        }
    }
}
impl core::fmt::Display for Flaw {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self, f)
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
