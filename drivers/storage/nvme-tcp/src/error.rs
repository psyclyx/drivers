//! Everything that can go wrong, as data.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout` (a
//! [`Wait`] that elapsed), `Gone` (the stream closed: the transport's
//! surprise removal), `Invalid`, `Unsupported` and `Device` (a [`Fault`]:
//! the controller broke the protocol, terminated the connection, or a
//! command failed). Linux turns every protocol failure on a queue into
//! `nvme_tcp_error_recovery()`; [`crate::ctrl::escalation`] is that
//! decision as a pure function of the error.

use nvme_spec::Status;

use crate::ctrl::State;
use crate::wire::PduError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// The ICResp answering this queue's ICReq (Linux: the socket's
        /// 10 s receive timeout in `nvme_tcp_init_connection()`).
        IcResp { qid: u16 } => "ICResp on queue {qid}",
        /// The completion of this queue's fabrics Connect.
        Connect { qid: u16 } => "Connect completion on queue {qid}",
        /// A Property Get or Set completion.
        Property { offset: u32 } => "Property Get/Set of {offset:#x}",
        /// `CSTS.RDY` to become 1 after setting `CC.EN` (Linux: "initialisation").
        Ready => "CSTS.RDY to set (initialisation)",
        /// `CSTS.SHST` to report shutdown complete (Linux: "shutdown").
        ShutdownComplete => "CSTS.SHST = complete (shutdown)",
        /// An admin command's completion.
        AdminCompletion { opcode: u8 } => "completion of admin command {opcode:#04x}",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// Every command slot of the queue is in use.
        QueueFull => "no free command slot",
        /// The queue has not finished its ICReq/ICResp exchange.
        NotEstablished => "queue has not completed ICReq/ICResp",
        /// The operation needs the controller in another state.
        NotReady { state: State } => "controller is {state:?}, operation needs another state",
        /// The operation needs Identify Controller data.
        NotIdentified => "controller not identified yet",
        /// Queue id 0 is the admin queue and cannot be an I/O queue.
        QueueId(u16) => "invalid I/O queue id {}",
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A host page shift outside 12..=27.
        PageShift(u8) => "page shift {} outside 12..=27",
        /// A codec rejected an argument.
        Spec(nvme_spec::Invalid) => "{}",
    }

    /// Controller properties this host does not support.
    pub enum Unsupported {
        /// The host page size is outside `CAP.MPSMIN..=CAP.MPSMAX`
        /// (`nvme_enable_ctrl()`: "Minimum device page size %u too large for host").
        PageSize { host_shift: u8, min_shift: u8, max_shift: u8 }
            => "host page shift {host_shift} outside controller range {min_shift}..={max_shift}",
        /// ICResp `PFV` is not 1.0 ("bad pfv returned").
        Pfv(u16) => "PDU format version {} in ICResp",
        /// ICResp `CPDA` is not 0 ("unsupported cpda returned").
        Cpda(u8) => "controller PDU data alignment {} (only 0 is supported)",
        /// The controller enabled other digests than the host asked for
        /// ("header/data digest mismatch").
        Digests { header: bool, data: bool } => "digest mismatch: controller header {header}, data {data}",
        /// ICResp `MAXH2CDATA` is not a multiple of 4 or below 4096
        /// ("invalid maxh2cdata returned").
        MaxH2cData(u32) => "MAXH2CDATA {} invalid",
        /// Identify `ICDOFF` is not 0 ("icdoff is not supported!").
        Icdoff(u16) => "in-capsule data offset {} (only 0 is supported)",
        /// Identify `SGLS` says no SGLs ("Mandatory sgls are not supported!").
        Sgl => "the controller does not support SGLs",
        /// Identify `IOCCSZ` below 4 (`nvme_check_ctrl_fabric_info()`).
        Ioccsz(u32) => "IOCCSZ {} below 4",
        /// Identify `IORCSZ` below 1 (`nvme_check_ctrl_fabric_info()`).
        Iorcsz(u32) => "IORCSZ {} below 1",
        /// Identify `KAS` is 0 ("keep-alive support is mandatory for fabrics").
        KeepAlive => "the controller does not support Keep Alive",
        /// The Connect response requires DH-HMAC-CHAP authentication or
        /// secure channel concatenation, which this host does not implement.
        Authentication { qid: u16 } => "queue {qid}: the controller requires authentication",
    }

    /// What the controller did wrong, or reported.
    pub enum Fault {
        /// A PDU's header broke the framing rules.
        Pdu(PduError) => "malformed PDU: {}",
        /// A header digest did not match ("header digest error").
        HeaderDigest { got: u32, want: u32 } => "header digest error: got {got:#x}, want {want:#x}",
        /// A PDU type the host does not expect now.
        UnexpectedPdu(u8) => "unexpected pdu type {:#x}",
        /// A completion, R2T or data for a command id that is not in
        /// flight ("got bad cqe.command_id").
        BadCid(u16) => "unknown command id {:#x}",
        /// C2HData for a command that reads nothing, or more than it reads
        /// ("unexpected data", "no space in request").
        UnexpectedData { cid: u16, offset: u32, length: u32 }
            => "command {cid:#x}: unexpected data {length} bytes at {offset}",
        /// An R2T for a command that writes nothing, of zero length, out of
        /// range, or while data is still being sent ("unexpected r2t").
        UnexpectedR2t { cid: u16, offset: u32, length: u32 }
            => "command {cid:#x}: unexpected R2T for {length} bytes at {offset}",
        /// C2HData with `SUCCESS` but not `LAST`.
        SuccessNotLast(u16) => "command {:#x}: SUCCESS set but not last PDU",
        /// A read completed successfully without all its data ("short data-in").
        ShortRead { cid: u16, got: u32, want: u32 } => "command {cid:#x}: short data-in, got {got} of {want}",
        /// The caller's payload had no room (or no bytes) where the
        /// command's data goes.
        Payload { cid: u16, offset: u32 } => "command {cid:#x}: payload has no bytes at offset {offset}",
        /// The controller terminated the connection (C2HTermReq).
        Terminated { fes: u16, fei: u32 } => "controller terminated the connection (FES {fes:#x}, FEI {fei:#x})",
        /// An admin or fabrics command completed with an error status.
        Command { opcode: u8, status: Status } => "command {opcode:#04x} failed: {status}",
        /// A Connect completed with an error status (`nvmf_log_connect_error()`).
        Connect { qid: u16, status: Status, info: u32 } => "queue {qid}: Connect failed: {status:?} ({info:#x})",
        /// Identify `CNTLID` differs from the one Connect returned ("Mismatching
        /// cntlid: Connect %u vs Identify %u, rejecting").
        Cntlid { connect: u16, identify: u16 } => "Connect returned controller {connect}, Identify says {identify}",
        /// A Keep Alive went unanswered for the whole Keep Alive Timeout.
        KeepAlive => "keep alive timed out",
        /// `CSTS.CFS` is set: the controller declared a fatal error.
        Fatal { csts: u32 } => "controller fatal status (CSTS={csts:#x})",
        /// The queue failed earlier; it must be reconnected.
        Failed => "queue failed earlier and needs a reconnect",
    }
}

impl From<nvme_spec::Invalid> for Invalid {
    fn from(e: nvme_spec::Invalid) -> Self {
        match e {
            nvme_spec::Invalid::BufferTooSmall { need, have } => {
                Invalid::BufferTooSmall { need, have }
            }
            other => Invalid::Spec(other),
        }
    }
}
