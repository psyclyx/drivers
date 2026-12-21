//! Boot, firmware and packet errors.
hw::errors! {
    /// Bounded device operations.
    pub enum Wait {
        /// WLAN domain power.
        Domain => "WLAN domain power",
        /// Interface reset.
        Reset => "NCI soft reset",
        /// Core reset and clock controls.
        Clock => "NCI core control",
        /// Release from halt to shared pointer.
        Firmware => "fullmac firmware start",
        /// Completion DMA visibility.
        Sync => "fullmac DMA completion",
        /// Host mailbox ownership.
        Mailbox => "fullmac mailbox",
        /// Device power state acknowledgement.
        Sleep => "fullmac D3 acknowledgement",
        /// Confirm firmware virtual interface creation or removal.
        Interface => "fullmac IF event",
        /// Command acknowledgement and response.
        Ioctl => "fullmac firmware command",
        /// Cleanup following a failed operation.
        Release => "fullmac unwind",
    }
    /// Host errors and temporary backpressure.
    pub enum Invalid {
        /// Wrong phase in the controller lifetime.
        State => "fullmac state",
        /// Invalid size, DMA mask or timings.
        Config => "fullmac configuration",
        /// Missing or oversized firmware component.
        Firmware => "invalid firmware image",
        /// Malformed configuration, calibration or trailer.
        Variables => "invalid firmware variables",
        /// Invalid device RAM address.
        Address => "invalid device RAM range",
        /// Invalid descriptor memory or payload segment.
        Dma => "invalid DMA mapping",
        /// Clashing ID or no free packet record.
        Token => "fullmac packet ID",
        /// Bad control request or parameters.
        Command => "invalid fullmac command",
        /// Wrong flow ring or state.
        Flow => "invalid fullmac flow",
        /// Packet size, header or priority.
        Frame => "invalid Ethernet frame",
        /// Channel definition or channel specification.
        Channel => "invalid fullmac channel",
        /// Unsupported authentication, cipher or key.
        Security => "invalid fullmac security setting",
        /// Ring full. Reclaim completions first.
        Full => "fullmac ring full",
        /// Request already outstanding or not quiescent.
        Busy => "fullmac busy",
        /// Bad firmware event envelope.
        Event => "malformed fullmac event",
    }
    /// Unsupported implementations or firmware features.
    pub enum Unsupported {
        /// Firmware does not advertise Wi-Fi Direct support.
        Direct => "fullmac Wi-Fi Direct",
        /// Wrong PCI identity, chip or interconnect.
        Chip => "unknown fullmac device",
        /// Unrecognized device architecture.
        Core => "incompatible fullmac core",
        /// Unrecognized shared structure or capabilities.
        Ipc => "unsupported PCIe firmware IPC",
        /// Required external signal is absent.
        Wake => "missing external fullmac wake line",
        /// Device memory crosses an unavailable window.
        Window => "TCM window too small",
    }
    /// Device failures.
    pub enum Fault {
        /// Shared module power or transport failure.
        Radio {radio:crate::combo::Radio,kind:hw::Kind} => "fullmac {radio:?} power transition {kind:?}",
        /// Malformed interconnect table.
        Directory => "malformed NCI interconnect",
        /// Invalid module identification tuple.
        Cis => "malformed module identification",
        /// Output write, readback or host-wake sampling failed.
        Gpio => "fullmac GPIO transition",
        /// Unexpected system memory size.
        Ram {bytes:u32} => "invalid RAM size {bytes}",
        /// Invalid or changed retained type 0 configuration.
        Retained(hw::pci::SaveError) => "fullmac PCI snapshot {:?}",
        /// PCI register readback.
        Config {offset:u16, wanted:u32, got:u32} => "PCI configuration {offset:#x} wanted {wanted:#x} got {got:#x}",
        /// Boot ROM rejected a signed image.
        Verification {status:i32,stage:u16} => "fullmac ROM status {status} at stage {stage}",
        /// Firmware download readback.
        Download {address:u32} => "fullmac download at {address:#x}",
        /// Invalid shared data structure or pointer.
        Shared {address:u32} => "invalid fullmac shared data at {address:#x}",
        /// The requested PCIe or direct access power bit did not latch.
        Domain {direct:bool,mask:u32,requested:bool} => "power request {mask:#x} (direct {direct}, set {requested}) did not latch",
        /// Device-to-host mailbox mask failed readback.
        Mask {wanted:u16,got:u16} => "fullmac mailbox mask wanted {wanted:#x} got {got:#x}",
        /// The revision 9 early initialization record never reached INIT_END.
        Startup {state:u8} => "fullmac firmware initialization state {state}",
        /// The published shared pointer or firmware identity changed.
        Restart => "fullmac firmware restarted",
        /// Firmware halted or trapped.
        Halt => "fullmac firmware halted",
        /// Queue index outside advertised size.
        Index {ring:u16,index:u16} => "fullmac ring {ring} index {index}",
        /// Firmware rejected a control request (negative BCME status).
        Command {code:u32,status:i16} => "fullmac command {code} status {status}",
        /// The transmitted P2P negotiation was not acknowledged.
        Action {status:u32} => "Wi-Fi Direct transmission status {status}",
        /// One NAN subcommand failed. Earlier commands may already have completed.
        Nan {index:u8,id:u16,status:i32} => "NAN subcommand {index} ({id:#x}) status {status}",
        /// The response was absent, truncated or malformed.
        Response {code:u32} => "fullmac command {code} malformed response",
        /// Malformed, stale or unexpected response.
        Completion {kind:u8,id:u32} => "invalid fullmac completion {kind:#x} id {id}",
    }
}
