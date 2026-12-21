//! Processor errors with nested platform and firmware diagnostics.
hw::errors! {
    /// Bounded control operations.
    pub enum Wait{
        /// The local power controller did not accept an operation.
        Power=>"GXP power sequencer",
        /// Firmware failed to enter the required power state.
        Shutdown=>"GXP power gating",
        /// Firmware mailbox production or response.
        Queue=>"GXP mailbox",
        /// GSA manager delivery.
        Manager=>"GXP manager",
        /// MCU reset handshake.
        Reset=>"GXP reset handshake",
    }
    /// Invalid inputs and ownership.
    pub enum Invalid{
        /// Wrong processor state for this operation.
        State=>"GXP lifecycle",
        /// Resource configuration is inconsistent.
        Config=>"GXP configuration",
        /// A transaction or live client blocks this transition.
        Busy=>"GXP resources busy",
        /// Invalid or aliased DMA aperture.
        Memory=>"GXP DMA memory",
        /// Invalid GCIP wire descriptor.
        Data(gcip::Error)=>"GXP descriptor {:?}",
        /// Stale handle or an ungranted context.
        Client=>"GXP client",
        /// User command capacity is exhausted.
        Credit=>"GXP command credit",
        /// No free context slot or identity generation.
        Capacity=>"GXP context capacity",
        /// Refused mailbox request.
        Queue(gcip_mailbox::Invalid)=>"GXP mailbox {:?}",
        /// Refused DMA or clock request.
        Resource(gcip_runtime::Invalid)=>"GXP resources {:?}",
        /// Refused stream mapping.
        Stream(gs_ssmt::Invalid)=>"GXP routing {:?}",
        /// Invalid DSP ELF program or placement.
        Elf=>"GXP ELF segment",
    }
    /// Unsupported hardware or ABI.
    pub enum Unsupported{
        /// A protected standard-header production image is required.
        Firmware=>"GXP firmware authentication",
        /// Unsupported firmware configuration layout.
        Protocol=>"GXP firmware protocol",
        /// Both SSMTs must operate in client mode.
        Routing=>"GXP SSMT mode",
        /// Requested inter-IP fence transport is unavailable.
        Fences=>"GXP fence channel",
    }
    /// Reported faults.
    pub enum Fault{
        /// A programmed value was rejected.
        Readback(usize)=>"GXP register {:#x}",
        /// Unrecoverable firmware exception.
        Crash(u32)=>"GXP firmware exception {:#x}",
        /// Firmware declined the command.
        Status(u16)=>"GXP control status {}",
        /// Malformed or unexpected completion.
        Response=>"GXP completion",
        /// Mailbox protocol fault.
        Queue(gcip_mailbox::Error)=>"GXP mailbox {}",
        /// GSA rejected authentication or state transition.
        Manager(gsa::Error)=>"GXP secure service {}",
        /// Power or domain operation failed.
        Resource(gcip_runtime::Error)=>"GXP resources {}",
        /// Stream mapping failed.
        Stream(gs_ssmt::Error)=>"GXP routing {}",
        /// Inter-IP fence registration, completion or recovery.
        Fence(iif::Error)=>"GXP inter-IP fence {}",
        /// Processor denied a recovery reset.
        Denied=>"GXP recovery denied",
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
