//! Everything that can go wrong, as data.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout` (a
//! [`Wait`] that elapsed), `Gone` (a register read all ones), `Invalid`,
//! `Unsupported` and `Device` (a [`Fault`] the IOC reported). Linux turns
//! most of these into `-EFAULT` and a hard reset; the policy here is the
//! caller's, helped by [`crate::ctrl::next_escalation`].

use crate::ctrl::State;
use crate::queue::GeometryError;
use crate::wire::IocStatus;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// The IOC to leave RESET (`mpt3sas_base_make_ioc_ready()`: ten
        /// looks a second apart).
        ResetToReady => "IOC to leave the RESET state",
        /// The IOC to reach READY (`_base_wait_on_iocstate()`).
        IocReady => "IOC to reach the READY state",
        /// `MPI2_HIS_IOC2SYS_DB_STATUS` after the handshake doorbell
        /// (`_base_spin_on_doorbell_int()`).
        HandshakeStart => "IOC to take the handshake doorbell",
        /// `MPI2_HIS_SYS2IOC_DB_STATUS` to clear (`_base_wait_for_doorbell_ack()`).
        DoorbellAck => "IOC to read the doorbell",
        /// The first reply word of a handshake (`_base_wait_for_doorbell_int()`
        /// with the request's timeout).
        HandshakeReply { function: u8 } => "handshake reply to function {function:#04x}",
        /// A later reply word.
        HandshakeWord => "next handshake reply word",
        /// The IOC's last doorbell interrupt of a handshake.
        HandshakeEnd => "end of the handshake reply",
        /// `MPI2_DOORBELL_USED` to clear (`_base_wait_for_doorbell_not_used()`).
        DoorbellFree => "doorbell to be free",
        /// `MPI2_DIAG_DIAG_WRITE_ENABLE` after the unlock sequence
        /// (`mpt3sas_base_unlock_and_get_host_diagnostic()`).
        DiagUnlock => "host diagnostic write enable",
        /// `MPI2_DIAG_RESET_ADAPTER` to clear (`_base_diag_reset()`).
        DiagReset => "diagnostic reset to finish",
        /// COREDUMP to end before a reset
        /// (`mpt3sas_base_wait_for_coredump_completion()`).
        Coredump => "IOC to finish its coredump",
        /// The reply to a request posted through a descriptor
        /// (`wait_for_completion_timeout()` on `config_cmds`, `base_cmds`,
        /// `port_enable_cmds`, `tm_cmds`).
        Reply { function: u8 } => "reply to function {function:#04x}",
    }

    /// Arguments or states the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the IOC requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A buffer whose addresses share one upper half crosses a 4 GiB
        /// boundary (`mpt3sas_check_same_4gb_region()`).
        Crosses4GiB => "buffer crosses a 4 GiB boundary",
        /// More scatter gather entries than the request and its chains hold.
        TooManySegments { have: usize, max: usize } => "{have} segments, at most {max}",
        /// A segment longer than an MPI element's 24-bit length.
        SegmentTooLong => "segment longer than 16 MiB - 1",
        /// A CDB longer than 16 bytes (32-byte CDBs are not built).
        CdbLength(u8) => "CDB of {} bytes",
        /// The facts and the caller's choices make no message unit.
        Geometry(GeometryError) => "message unit geometry: {:?}",
        /// A reply queue (MSI-X index) the message unit does not have.
        Queue(u8) => "no reply queue {}",
        /// No free SCSI IO slot.
        QueueFull => "no free command slot",
        /// The internal request slot is in use (one control request, one
        /// task management request at a time).
        Busy => "internal request slot busy",
        /// A SMID that is not an outstanding SCSI IO.
        Smid(u16) => "SMID {} is not outstanding",
        /// The operation is not legal in this lifecycle state.
        State { state: State } => "controller is {state:?}",
        /// IOC Facts have not been read yet.
        NoFacts => "IOC facts not read",
        /// A [`crate::io::MuState`] no message unit of this geometry can be in.
        MuState => "message unit state does not fit the geometry",
    }

    /// IOC properties this driver does not support.
    pub enum Unsupported {
        /// An IOC whose `MsgVersion` is not MPI 2.x (MPI 1.5 parts are
        /// Linux's `mptsas`).
        MsgVersion { version: u16 } => "MPI message version {version:#06x}",
        /// `is_mcpu_endpoint`: request frames must be cloned into BAR0.
        McpuEndpoint => "MPI endpoint (mCPU) message units",
        /// A message unit reset without `MPI2_IOCFACTS_CAPABILITY_EVENT_REPLAY`.
        MessageUnitReset => "message unit reset (no EVENT_REPLAY capability)",
    }

    /// What the IOC reported.
    pub enum Fault {
        /// The IOC is in `MPI2_IOC_STATE_FAULT`.
        Ioc { code: u16 } => "IOC fault {code:#06x}",
        /// The IOC is in `MPI2_IOC_STATE_COREDUMP`.
        Coredump { code: u16 } => "IOC coredump {code:#06x}",
        /// `MPI2_DOORBELL_USED` before a handshake ("doorbell is in use";
        /// Linux issues a diagnostic reset).
        DoorbellInUse => "doorbell in use",
        /// The IOC is in a state no MPI IOC reports.
        UnknownState { doorbell: u32 } => "unknown IOC state (doorbell {doorbell:#010x})",
        /// A reply with a bad status (`IOCStatus`, `IOCLogInfo`).
        Request { function: u8, status: IocStatus, log_info: u32 } => "function {function:#04x} failed: {status} (log info {log_info:#010x})",
        /// A config reply or page for another page than requested
        /// (Linux panics: "Firmware BUG").
        ConfigMismatch => "config reply does not match the page requested",
        /// A task management request the IOC did not carry out.
        TaskManagement { response_code: u8, status: IocStatus } => "task management failed: response {response_code:#04x}, {status}",
        /// The adapter is stopped.
        Stopped => "adapter stopped",
    }
}
