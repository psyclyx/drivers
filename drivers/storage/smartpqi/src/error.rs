//! Everything that can go wrong, as data.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout` (a
//! [`Wait`] that elapsed), `Gone` (a register read all ones), `Invalid`,
//! `Unsupported` and `Device` (a [`Fault`] the controller reported).
//! Linux turns most of these into `-ENODEV`/`-ETIMEDOUT`/`-EIO` or takes
//! the controller offline (`pqi_take_ctrl_offline()`); the policy here is
//! the caller's, helped by [`crate::ctrl::Escalation`].

use crate::ctrl::State;
use crate::regs::ShutdownReason;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `SIS_CTRL_KERNEL_UP` in the firmware status
        /// (`sis_wait_for_ctrl_ready()`).
        SisReady => "the SIS firmware kernel to come up",
        /// `SIS_CMD_COMPLETE` after a mailbox command (`sis_send_sync_cmd()`).
        SisCommand { cmd: u32 } => "SIS command {cmd:#x} to complete",
        /// A host-to-controller doorbell bit to clear
        /// (`sis_wait_for_doorbell_bit_to_clear()`).
        SisDoorbell { bit: u32 } => "SIS doorbell bit {bit:#x} to clear",
        /// The PQI signature, IDLE and ALL_REGISTERS_READY
        /// (`pqi_wait_for_pqi_mode_ready()`).
        PqiReady => "the controller to enter PQI mode",
        /// `PQI_RESET_ACTION_COMPLETED` (`pqi_wait_for_pqi_reset_completion()`).
        PqiReset => "the PQI device reset to complete",
        /// `function_and_status_code` back to IDLE after creating the admin
        /// queue pair (`pqi_create_admin_queues()`).
        AdminCreate => "the admin queue pair to be created",
        /// An admin response (`pqi_poll_for_admin_response()`).
        Admin { function: u8 } => "the response to admin function {function:#04x}",
        /// A synchronous request's response on the control queue
        /// (`pqi_wait_for_completion_io()`).
        Request { iu: u8 } => "the response to IU {iu:#04x}",
        /// A LUN reset's TMF response (`pqi_wait_for_lun_reset_completion()`).
        LunReset => "the LUN reset to complete",
        /// Inbound queues to drain before a LUN reset
        /// (`pqi_wait_until_inbound_queues_empty()`).
        InboundDrain => "the inbound queues to drain",
        /// A LUN's outstanding commands after its reset
        /// (`pqi_device_wait_for_pending_io()`).
        PendingIo => "the LUN's outstanding commands to complete",
        /// A firmware feature update that Linux does not check
        /// (`pqi_process_firmware_features()` logs and goes on).
        FeatureUpdate => "the firmware feature update",
        /// The cache flush of a shutdown, whose failure Linux only logs
        /// (`pqi_shutdown()`).
        ShutdownFlush => "the shutdown cache flush",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the structure requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// More scatter/gather entries than the IU and chain buffer hold.
        TooManySegments { have: usize, max: usize } => "{have} segments, at most {max}",
        /// A CDB longer than the IU's 16 bytes.
        CdbLength(u8) => "CDB of {} bytes",
        /// The operation is not legal in this lifecycle state.
        State { state: State } => "controller is {state:?}",
        /// No free request id (the tag set is full).
        QueueFull => "no free request slot",
        /// The inbound queue has no room for the IU now (Linux keeps it
        /// on the request list; the caller retries after completions).
        Busy => "inbound queue full",
        /// A queue of zero slots, or more than one queue takes.
        Slots { slots: u32, max: u32 } => "{slots} request slots, at most {max}",
        /// A queue's request ids overlap the control path's or fall
        /// outside the error buffer.
        RequestIds { first: u16, slots: u32, max: u32 } => "request ids {first}.. ({slots}) beyond the error buffer's {max}",
        /// More elements than the firmware's queues take.
        Elements { have: u32, max: u32 } => "{have} queue elements, at most {max}",
        /// No queue ids left (`max_inbound_queues` / `max_outbound_queues`).
        QueueIds => "no queue ids left",
        /// The queue was not created (or was deleted).
        NotCreated => "queue not created on the controller",
        /// A [`crate::io::QueueState`] no queue of the given shape can be in.
        QueueState => "queue state does not fit the queue",
        /// A tag that is not outstanding.
        Tag(u8) => "tag {} is not outstanding",
    }

    /// Controller properties this driver does not support.
    pub enum Unsupported {
        /// `SIS_EXTENDED_PROPERTIES_SUPPORTED` clear: not a PQI controller.
        ExtendedProperties { properties: u32 } => "no SIS extended properties (properties {properties:#x})",
        /// `SIS_SMARTARRAY_FEATURES_SUPPORTED | SIS_PQI_MODE_SUPPORTED` not both set.
        PqiMode { extended: u32 } => "PQI mode not supported (extended properties {extended:#x})",
        /// `max_iq_element_length` below 128.
        IqElementLength(u32) => "max. inbound queue element length of {} is less than 128",
        /// `max_oq_element_length` below 16.
        OqElementLength(u32) => "max. outbound queue element length of {} is less than 16",
        /// `max_inbound_iu_length` below 128.
        InboundIuLength(u16) => "max. inbound IU length of {} is less than 128",
        /// No inbound spanning.
        InboundSpanning => "the controller does not support inbound spanning",
        /// Outbound spanning ("this driver does not" support it).
        OutboundSpanning => "the controller supports outbound spanning but this driver does not",
        /// A REPORT PHYSICAL LUNS answer in a format other than 2 or 4.
        ReportFormat(u8) => "RPL returned unsupported data format {}",
    }

    /// What the controller reported.
    pub enum Fault {
        /// `SIS_CTRL_KERNEL_PANIC`: the controller is offline; mailbox 7.
        KernelPanic { code: u32 } => "controller is offline: status code {code:#x}",
        /// A SIS command completed with a status other than success.
        SisCommand { cmd: u32, status: u32 } => "SIS command {cmd:#x} failed: status {status:#x}",
        /// An admin response that is not a valid success for its request.
        Admin { function: u8, status: u8 } => "admin function {function:#04x} failed: status {status:#x}",
        /// A queue index register offset outside the BAR window.
        IndexOffset { offset: u64 } => "queue index register offset {offset:#x} outside the BAR",
        /// An outbound producer index out of range (`PQI_IO_PI_OUT_OF_RANGE`,
        /// `PQI_EVENT_PI_OUT_OF_RANGE`).
        ProducerIndex { pi: u32, elements: u32 } => "producer index {pi} out of range (0-{elements})",
        /// An inbound consumer index out of range.
        ConsumerIndex { ci: u32, elements: u32 } => "consumer index {ci} out of range (0-{elements})",
        /// A synchronous request failed (`-EIO`).
        Request { iu: u8, data_out: u8, status: u8 } => "IU {iu:#04x} failed: data-out result {data_out:#x}, SCSI status {status:#x}",
        /// A synchronous request was aborted (`PQI_CMD_STATUS_ABORTED`).
        Aborted { iu: u8 } => "IU {iu:#04x} aborted",
        /// A response of a type the request cannot get (`PQI_UNEXPECTED_IU_TYPE`).
        UnexpectedIu { iu: u8 } => "unexpected IU type {iu:#04x}",
        /// A vendor general response status other than success.
        VendorGeneral { status: u16 } => "vendor general request failed: status {status:#x}",
        /// A LUN reset TMF the firmware rejected or failed.
        Tmf { code: u8 } => "task management function failed (response code {code})",
        /// The controller is offline (`pqi_take_ctrl_offline()`).
        Offline { reason: ShutdownReason } => "controller offline: {reason}",
    }
}
