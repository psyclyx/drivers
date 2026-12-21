//! Processor errors with nested platform and firmware diagnostics.
hw::errors! {
    /// Bounded control operations.
    pub enum Wait{
        /// The local power controller did not accept an operation.
        Power=>"Edge TPU power sequencer",
        /// Firmware failed to enter the required power state.
        Shutdown=>"Edge TPU power gating",
        /// Firmware mailbox production or response.
        Queue=>"Edge TPU mailbox",
        /// GSA manager delivery.
        Manager=>"Edge TPU manager",

    }
    /// Invalid inputs and ownership.
    pub enum Invalid{
        /// Wrong processor state for this operation.
        State=>"Edge TPU lifecycle",
        /// Resource configuration is inconsistent.
        Config=>"Edge TPU configuration",
        /// A transaction or live client blocks this transition.
        Busy=>"Edge TPU resources busy",
        /// Invalid or aliased DMA aperture.
        Memory=>"Edge TPU DMA memory",
        /// Invalid GCIP wire descriptor.
        Data(gcip::Error)=>"Edge TPU descriptor {:?}",
        /// Stale handle or an ungranted context.
        Client=>"Edge TPU client",
        /// User command capacity is exhausted.
        Credit=>"Edge TPU command credit",
        /// No free context slot or identity generation.
        Capacity=>"Edge TPU context capacity",
        /// Refused mailbox request.
        Queue(gcip_mailbox::Invalid)=>"Edge TPU mailbox {:?}",
        /// Refused DMA or clock request.
        Resource(gcip_runtime::Invalid)=>"Edge TPU resources {:?}",
        /// Refused stream mapping.
        Stream(gs_ssmt::Invalid)=>"Edge TPU routing {:?}",
        /// An input fence has not signalled yet.
        Waiting=>"Edge TPU pending input",
        /// An input fence has signalled an error.
        Dependency(iif::Failure)=>"Edge TPU failed dependency {:?}",
        /// Invalid external mailbox selection.
        Peer=>"Edge TPU external mailbox",
    }
    /// Unsupported hardware or ABI.
    pub enum Unsupported{
        /// A protected standard-header production image is required.
        Firmware=>"Edge TPU firmware authentication",
        /// Unsupported firmware configuration layout.
        Protocol=>"Edge TPU firmware protocol",
        /// Both SSMTs must operate in client mode.
        Routing=>"Edge TPU SSMT mode",
        /// This implementation supports single-shot host fences only.
        Fence=>"Edge TPU host fence type",
    }
    /// Reported faults.
    pub enum Fault{
        /// A programmed value was rejected.
        Readback(usize)=>"Edge TPU register {:#x}",
        /// Unrecoverable firmware exception.
        Crash(u32)=>"Edge TPU firmware exception {:#x}",
        /// Firmware declined the command.
        Status(u16)=>"Edge TPU control status {}",
        /// The firmware did not release a temporary bus-speed block.
        Unblock(u16)=>"Edge TPU bus release status {}",
        /// Malformed or unexpected completion.
        Response=>"Edge TPU completion",
        /// Mailbox protocol fault.
        Queue(gcip_mailbox::Error)=>"Edge TPU mailbox {}",
        /// GSA rejected authentication or state transition.
        Manager(gsa::Error)=>"Edge TPU secure service {}",
        /// Power or domain operation failed.
        Resource(gcip_runtime::Error)=>"Edge TPU resources {}",
        /// Stream mapping failed.
        Stream(gs_ssmt::Error)=>"Edge TPU routing {}",
        /// Inter-IP fence registration, completion or recovery.
        Fence(iif::Error)=>"Edge TPU inter-IP fence {}",
        /// Firmware failed to answer a software watchdog ping.
        Watchdog=>"Edge TPU software watchdog",
    }
}
pub(crate) fn resource(e: gcip_runtime::Error) -> Error {
    match e {
        gcip_runtime::Error::Gone => Error::Gone,
        gcip_runtime::Error::Invalid(i) => Invalid::Resource(i).into(),
        _ => Fault::Resource(e).into(),
    }
}
pub(crate) fn route(e: gs_ssmt::Error) -> Error {
    match e {
        gs_ssmt::Error::Gone => Error::Gone,
        gs_ssmt::Error::Invalid(i) => Invalid::Stream(i).into(),
        _ => Fault::Stream(e).into(),
    }
}
pub(crate) fn queue(e: gcip_mailbox::Error) -> Error {
    match e {
        gcip_mailbox::Error::Gone => Error::Gone,
        gcip_mailbox::Error::Invalid(i) => Invalid::Queue(i).into(),
        gcip_mailbox::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Queue,
            timeout,
        },
        _ => Fault::Queue(e).into(),
    }
}
pub(crate) fn secure(e: gsa::Error) -> Error {
    match e {
        gsa::Error::Gone => Error::Gone,
        gsa::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Manager,
            timeout,
        },
        _ => Fault::Manager(e).into(),
    }
}
pub(crate) fn fence(e: iif::Error) -> Error {
    if e == iif::Error::Gone {
        Error::Gone
    } else {
        Fault::Fence(e).into()
    }
}
