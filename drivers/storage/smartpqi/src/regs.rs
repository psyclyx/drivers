//! The controller's BAR 0 (`struct pqi_ctrl_registers` in `smartpqi.h`):
//! the legacy SIS registers the driver uses before PQI mode, the SIS
//! mailboxes, and at `0x4000` the PQI device registers the PQI
//! specification defines (`struct pqi_device_registers`).
//!
//! Register names are the struct members' in upper case (PQI ones with a
//! `PQI_` prefix where the bare name would be ambiguous); constants keep
//! their Linux `#define` names. The operational queues' producer and
//! consumer index registers have no fixed offset: the firmware reports
//! each one (relative to [`PQI_DEVICE_REGISTERS_OFFSET`]) when the queue
//! is created, so they are not rows of the map.

use hw::bitfield;

/// `PQI_DEVICE_REGISTERS_OFFSET`: where the PQI registers start in BAR 0
/// ("we can't map them at offset 0 because that would break
/// compatibility with the SIS registers").
pub const PQI_DEVICE_REGISTERS_OFFSET: usize = 0x4000;

hw::regs! {
    /// BAR 0 of a SmartPQI controller.
    pub map PQI {
        /// `sis_host_to_ctrl_doorbell`: `SIS_CMD_READY` submits the
        /// mailbox command (INIT_BASE_STRUCT_ADDRESS hands the base struct
        /// to the firmware), the other bits ask for a mode change.
        SIS_HOST_TO_CTRL_DOORBELL: u32 = 0x20;
        /// `sis_interrupt_mask`.
        // linux: sis_send_sync_cmd() masks every interrupt here; a mask publishes nothing.
        SIS_INTERRUPT_MASK: u32 = 0x34, unordered;
        /// `sis_ctrl_to_host_doorbell`: `SIS_CMD_COMPLETE`.
        SIS_CTRL_TO_HOST_DOORBELL: SisDoorbell = 0x9c;
        /// `sis_ctrl_to_host_doorbell_clear`.
        SIS_CTRL_TO_HOST_DOORBELL_CLEAR: u32 = 0xa0, unordered;
        /// `sis_driver_scratch`: the driver's note of the mode it left the
        /// controller in (`PQI_DRIVER_SCRATCH_*`), kept across driver loads.
        SIS_DRIVER_SCRATCH: u32 = 0xb0, unordered;
        /// `sis_product_identifier`: product id (bits 0..8) and revision
        /// (bits 8..16).
        SIS_PRODUCT_IDENTIFIER: u32 = 0xb4;
        /// `sis_firmware_status`.
        SIS_FIRMWARE_STATUS: SisStatus = 0xbc;
        /// `sis_ctrl_shutdown_reason_code` (firmware triage).
        SIS_CTRL_SHUTDOWN_REASON_CODE: u32 = 0xcc, unordered;
        /// `sis_mailbox[8]`: command and parameters in, status and results out.
        // linux: sis_send_sync_cmd(); the doorbell, not a mailbox, hands the command over.
        SIS_MAILBOX: u32 = 0x1000, array(8, 4), unordered;
        /// `signature`: `"PQI DREG"` once the controller is in PQI mode.
        PQI_SIGNATURE: u64 = 0x4000;
        /// `function_and_status_code`: `PQI_CREATE_ADMIN_QUEUE_PAIR` /
        /// `PQI_DELETE_ADMIN_QUEUE_PAIR` in, `PQI_STATUS_IDLE` when done.
        PQI_FUNCTION_AND_STATUS_CODE: u8 = 0x4008;
        /// `max_admin_iq_elements`.
        PQI_MAX_ADMIN_IQ_ELEMENTS: u8 = 0x4010;
        /// `max_admin_oq_elements`.
        PQI_MAX_ADMIN_OQ_ELEMENTS: u8 = 0x4011;
        /// `admin_iq_element_length` (16-byte units).
        PQI_ADMIN_IQ_ELEMENT_LENGTH: u8 = 0x4012;
        /// `admin_oq_element_length` (16-byte units).
        PQI_ADMIN_OQ_ELEMENT_LENGTH: u8 = 0x4013;
        /// `max_reset_timeout` (100 ms units).
        PQI_MAX_RESET_TIMEOUT: u16 = 0x4014;
        /// `legacy_intx_status`: `PQI_LEGACY_INTX_PENDING`.
        PQI_LEGACY_INTX_STATUS: u32 = 0x4018;
        /// `legacy_intx_mask_set`.
        // linux: pqi_configure_legacy_intx(): an interrupt mask publishes nothing.
        PQI_LEGACY_INTX_MASK_SET: u32 = 0x401c, unordered;
        /// `legacy_intx_mask_clear`.
        PQI_LEGACY_INTX_MASK_CLEAR: u32 = 0x4020, unordered;
        /// `device_status`: `PQI_DEVICE_STATE_*`.
        PQI_DEVICE_STATUS: u32 = 0x4040;
        /// `admin_iq_pi_offset`: where the admin IQ producer index register
        /// is (valid after the admin queue pair is created).
        PQI_ADMIN_IQ_PI_OFFSET: u64 = 0x4048;
        /// `admin_oq_ci_offset`.
        PQI_ADMIN_OQ_CI_OFFSET: u64 = 0x4050;
        /// `admin_iq_element_array_addr`.
        // linux: pqi_create_admin_queues(); the function code write is what publishes.
        PQI_ADMIN_IQ_ELEMENT_ARRAY_ADDR: u64 = 0x4058, unordered;
        /// `admin_oq_element_array_addr`.
        PQI_ADMIN_OQ_ELEMENT_ARRAY_ADDR: u64 = 0x4060, unordered;
        /// `admin_iq_ci_addr`.
        PQI_ADMIN_IQ_CI_ADDR: u64 = 0x4068, unordered;
        /// `admin_oq_pi_addr`.
        PQI_ADMIN_OQ_PI_ADDR: u64 = 0x4070, unordered;
        /// `admin_iq_num_elements`, `admin_oq_num_elements` and
        /// `admin_queue_int_msg_num`, written as one dword.
        PQI_ADMIN_QUEUE_PARAMS: AdminQueueParams = 0x4078, unordered;
        /// `device_error`.
        PQI_DEVICE_ERROR: u32 = 0x4080;
        /// `error_details`.
        PQI_ERROR_DETAILS: u64 = 0x4088;
        /// `device_reset`: `union pqi_reset_register`.
        PQI_DEVICE_RESET: DeviceReset = 0x4090, unordered;
        /// `power_action`.
        PQI_POWER_ACTION: u32 = 0x4094, unordered;
    }
}

bitfield! {
    /// `sis_firmware_status`.
    pub struct SisStatus(u32) {
        /// `SIS_CTRL_KERNEL_FW_TRIAGE`: `enum sis_fw_triage_status`.
        FW_TRIAGE: [0..2],
        /// `SIS_CTRL_KERNEL_CTRL_LOGGING`.
        CTRL_LOGGING: [2],
        /// `SIS_CTRL_KERNEL_CTRL_LOGGING_STATUS >> 3`.
        CTRL_LOGGING_STATUS: [3..5],
        /// `SIS_CTRL_KERNEL_UP`: the firmware takes SIS commands.
        KERNEL_UP: [7],
        /// `SIS_CTRL_KERNEL_PANIC`: the controller is offline; mailbox 7
        /// holds a status code.
        KERNEL_PANIC: [8],
    }
}

impl SisStatus {
    /// `sis_is_firmware_running()`: not panicked. A status of all ones
    /// counts as running, as in Linux (the caller tells a departed device
    /// apart by the all-ones read).
    #[inline]
    #[must_use]
    pub const fn firmware_running(self) -> bool {
        self.is_all_ones() || !self.is_set(Self::KERNEL_PANIC)
    }
}

bitfield! {
    /// `sis_ctrl_to_host_doorbell`.
    pub struct SisDoorbell(u32) {
        /// `SIS_CMD_COMPLETE`.
        CMD_COMPLETE: [12],
    }
}

bitfield! {
    /// The dword at `admin_iq_num_elements` (`pqi_create_admin_queues()`).
    pub struct AdminQueueParams(u32) {
        /// `admin_iq_num_elements`.
        IQ_ELEMENTS: [0..8],
        /// `admin_oq_num_elements`.
        OQ_ELEMENTS: [8..16],
        /// `admin_queue_int_msg_num`.
        INT_MSG_NUM: [16..32],
    }
}

bitfield! {
    /// `union pqi_reset_register`.
    pub struct DeviceReset(u32) {
        /// `reset_type`: `PQI_RESET_TYPE_*`.
        RESET_TYPE: [0..3],
        /// `reset_action`: `PQI_RESET_ACTION_RESET` in,
        /// `PQI_RESET_ACTION_COMPLETED` out.
        RESET_ACTION: [5..8],
        /// `hold_in_pd1`.
        HOLD_IN_PD1: [8],
    }
}

// ---------------------------------------------------------------------------
// SIS (`smartpqi_sis.c`)
// ---------------------------------------------------------------------------

/// `SIS_CMD_GET_ADAPTER_PROPERTIES`.
pub const SIS_CMD_GET_ADAPTER_PROPERTIES: u32 = 0x19;
/// `SIS_CMD_INIT_BASE_STRUCT_ADDRESS`: the command that switches the
/// controller into PQI mode.
pub const SIS_CMD_INIT_BASE_STRUCT_ADDRESS: u32 = 0x1b;
/// `SIS_CMD_GET_PQI_CAPABILITIES`.
pub const SIS_CMD_GET_PQI_CAPABILITIES: u32 = 0x3000;

/// `SIS_REENABLE_SIS_MODE`.
pub const SIS_REENABLE_SIS_MODE: u32 = 0x1;
/// `SIS_ENABLE_MSIX`.
pub const SIS_ENABLE_MSIX: u32 = 0x40;
/// `SIS_ENABLE_INTX`.
pub const SIS_ENABLE_INTX: u32 = 0x80;
/// `SIS_SOFT_RESET`.
pub const SIS_SOFT_RESET: u32 = 0x100;
/// `SIS_CMD_READY`: submit the mailbox command.
pub const SIS_CMD_READY: u32 = 0x200;
/// `SIS_NOTIFY_KDUMP`.
pub const SIS_NOTIFY_KDUMP: u32 = 0x400;
/// `SIS_TRIGGER_SHUTDOWN`.
pub const SIS_TRIGGER_SHUTDOWN: u32 = 0x80_0000;
/// `SIS_PQI_RESET_QUIESCE`.
pub const SIS_PQI_RESET_QUIESCE: u32 = 0x100_0000;

/// `SIS_CMD_COMPLETE`.
pub const SIS_CMD_COMPLETE: u32 = 0x1000;
/// `SIS_CLEAR_CTRL_TO_HOST_DOORBELL`.
pub const SIS_CLEAR_CTRL_TO_HOST_DOORBELL: u32 = 0x1000;
/// `SIS_CMD_STATUS_SUCCESS`.
pub const SIS_CMD_STATUS_SUCCESS: u32 = 0x1;

/// `SIS_EXTENDED_PROPERTIES_SUPPORTED` (mailbox 1 of GET_ADAPTER_PROPERTIES).
pub const SIS_EXTENDED_PROPERTIES_SUPPORTED: u32 = 0x80_0000;
/// `SIS_SMARTARRAY_FEATURES_SUPPORTED` (mailbox 4).
pub const SIS_SMARTARRAY_FEATURES_SUPPORTED: u32 = 0x2;
/// `SIS_PQI_MODE_SUPPORTED`.
pub const SIS_PQI_MODE_SUPPORTED: u32 = 0x4;
/// `SIS_PQI_RESET_QUIESCE_SUPPORTED`.
pub const SIS_PQI_RESET_QUIESCE_SUPPORTED: u32 = 0x8;
/// `SIS_REQUIRED_EXTENDED_PROPERTIES`.
pub const SIS_REQUIRED_EXTENDED_PROPERTIES: u32 =
    SIS_SMARTARRAY_FEATURES_SUPPORTED | SIS_PQI_MODE_SUPPORTED;

/// `SIS_BASE_STRUCT_REVISION`.
pub const SIS_BASE_STRUCT_REVISION: u32 = 9;
/// `SIS_BASE_STRUCT_ALIGNMENT`.
pub const SIS_BASE_STRUCT_ALIGNMENT: u64 = 16;

/// `PQI_DRIVER_SCRATCH_PQI_MODE`.
pub const PQI_DRIVER_SCRATCH_PQI_MODE: u32 = 0x1;
/// `PQI_DRIVER_SCRATCH_FW_TRIAGE_SUPPORTED`.
pub const PQI_DRIVER_SCRATCH_FW_TRIAGE_SUPPORTED: u32 = 0x2;

// ---------------------------------------------------------------------------
// PQI device registers (`smartpqi_init.c`)
// ---------------------------------------------------------------------------

/// `PQI_DEVICE_SIGNATURE` as the little-endian `u64` `readq` returns.
pub const PQI_DEVICE_SIGNATURE: u64 = u64::from_le_bytes(*b"PQI DREG");

/// `PQI_STATUS_IDLE`.
pub const PQI_STATUS_IDLE: u8 = 0x0;
/// `PQI_CREATE_ADMIN_QUEUE_PAIR`.
pub const PQI_CREATE_ADMIN_QUEUE_PAIR: u8 = 1;
/// `PQI_DELETE_ADMIN_QUEUE_PAIR`.
pub const PQI_DELETE_ADMIN_QUEUE_PAIR: u8 = 2;

/// `PQI_DEVICE_STATE_POWER_ON_AND_RESET`.
pub const PQI_DEVICE_STATE_POWER_ON_AND_RESET: u32 = 0x0;
/// `PQI_DEVICE_STATE_STATUS_AVAILABLE`.
pub const PQI_DEVICE_STATE_STATUS_AVAILABLE: u32 = 0x1;
/// `PQI_DEVICE_STATE_ALL_REGISTERS_READY`.
pub const PQI_DEVICE_STATE_ALL_REGISTERS_READY: u32 = 0x2;
/// `PQI_DEVICE_STATE_ADMIN_QUEUE_PAIR_READY`.
pub const PQI_DEVICE_STATE_ADMIN_QUEUE_PAIR_READY: u32 = 0x3;
/// `PQI_DEVICE_STATE_ERROR`.
pub const PQI_DEVICE_STATE_ERROR: u32 = 0x4;

/// `PQI_RESET_ACTION_RESET`.
pub const PQI_RESET_ACTION_RESET: u32 = 0x1;
/// `PQI_RESET_ACTION_COMPLETED`.
pub const PQI_RESET_ACTION_COMPLETED: u32 = 0x2;
/// `PQI_RESET_TYPE_NO_RESET`.
pub const PQI_RESET_TYPE_NO_RESET: u32 = 0x0;
/// `PQI_RESET_TYPE_SOFT_RESET`.
pub const PQI_RESET_TYPE_SOFT_RESET: u32 = 0x1;
/// `PQI_RESET_TYPE_FIRM_RESET`.
pub const PQI_RESET_TYPE_FIRM_RESET: u32 = 0x2;
/// `PQI_RESET_TYPE_HARD_RESET`.
pub const PQI_RESET_TYPE_HARD_RESET: u32 = 0x3;

/// `PQI_LEGACY_INTX_MASK`.
pub const PQI_LEGACY_INTX_MASK: u32 = 0x1;
/// `PQI_LEGACY_INTX_PENDING`.
pub const PQI_LEGACY_INTX_PENDING: u32 = 0x1;

/// `enum pqi_ctrl_shutdown_reason`: why the driver took the controller
/// offline, written to `sis_ctrl_shutdown_reason_code` when the firmware
/// supports triage.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ShutdownReason {
    /// `PQI_IQ_NOT_DRAINED_TIMEOUT`.
    IqNotDrainedTimeout = 1,
    /// `PQI_LUN_RESET_TIMEOUT`.
    LunResetTimeout = 2,
    /// `PQI_IO_PENDING_POST_LUN_RESET_TIMEOUT`.
    IoPendingPostLunResetTimeout = 3,
    /// `PQI_NO_HEARTBEAT`.
    NoHeartbeat = 4,
    /// `PQI_FIRMWARE_KERNEL_NOT_UP`.
    FirmwareKernelNotUp = 5,
    /// `PQI_OFA_RESPONSE_TIMEOUT`.
    OfaResponseTimeout = 6,
    /// `PQI_INVALID_REQ_ID`.
    InvalidReqId = 7,
    /// `PQI_UNMATCHED_REQ_ID`.
    UnmatchedReqId = 8,
    /// `PQI_IO_PI_OUT_OF_RANGE`.
    IoPiOutOfRange = 9,
    /// `PQI_EVENT_PI_OUT_OF_RANGE`.
    EventPiOutOfRange = 10,
    /// `PQI_UNEXPECTED_IU_TYPE`.
    UnexpectedIuType = 11,
}

impl ShutdownReason {
    /// The code written to the register.
    #[inline]
    #[must_use]
    pub const fn code(self) -> u32 {
        self as u32
    }
}

impl core::fmt::Display for ShutdownReason {
    /// `pqi_ctrl_shutdown_reason_to_string()`.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::IqNotDrainedTimeout => "inbound queue not drained timeout",
            Self::LunResetTimeout => "LUN reset timeout",
            Self::IoPendingPostLunResetTimeout => "I/O pending timeout after LUN reset",
            Self::NoHeartbeat => "no controller heartbeat detected",
            Self::FirmwareKernelNotUp => "firmware kernel not ready",
            Self::OfaResponseTimeout => "OFA response timeout",
            Self::InvalidReqId => "invalid request ID",
            Self::UnmatchedReqId => "unmatched request ID",
            Self::IoPiOutOfRange => "I/O queue producer index out of range",
            Self::EventPiOutOfRange => "event queue producer index out of range",
            Self::UnexpectedIuType => "unexpected IU type",
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `pqi_verify_structures()`'s register offsets.
    #[test]
    fn offsets_match_the_linux_structs() {
        assert_eq!(SIS_HOST_TO_CTRL_DOORBELL.offset, 0x20);
        assert_eq!(SIS_INTERRUPT_MASK.offset, 0x34);
        assert_eq!(SIS_CTRL_TO_HOST_DOORBELL.offset, 0x9c);
        assert_eq!(SIS_CTRL_TO_HOST_DOORBELL_CLEAR.offset, 0xa0);
        assert_eq!(SIS_DRIVER_SCRATCH.offset, 0xb0);
        assert_eq!(SIS_PRODUCT_IDENTIFIER.offset, 0xb4);
        assert_eq!(SIS_FIRMWARE_STATUS.offset, 0xbc);
        assert_eq!(SIS_CTRL_SHUTDOWN_REASON_CODE.offset, 0xcc);
        assert_eq!(SIS_MAILBOX.at(7, 4).offset, 0x101c);
        let p = PQI_DEVICE_REGISTERS_OFFSET;
        assert_eq!(PQI_SIGNATURE.offset, p);
        assert_eq!(PQI_FUNCTION_AND_STATUS_CODE.offset, p + 0x8);
        assert_eq!(PQI_MAX_ADMIN_IQ_ELEMENTS.offset, p + 0x10);
        assert_eq!(PQI_MAX_RESET_TIMEOUT.offset, p + 0x14);
        assert_eq!(PQI_LEGACY_INTX_STATUS.offset, p + 0x18);
        assert_eq!(PQI_LEGACY_INTX_MASK_CLEAR.offset, p + 0x20);
        assert_eq!(PQI_DEVICE_STATUS.offset, p + 0x40);
        assert_eq!(PQI_ADMIN_IQ_PI_OFFSET.offset, p + 0x48);
        assert_eq!(PQI_ADMIN_OQ_CI_OFFSET.offset, p + 0x50);
        assert_eq!(PQI_ADMIN_IQ_ELEMENT_ARRAY_ADDR.offset, p + 0x58);
        assert_eq!(PQI_ADMIN_OQ_ELEMENT_ARRAY_ADDR.offset, p + 0x60);
        assert_eq!(PQI_ADMIN_IQ_CI_ADDR.offset, p + 0x68);
        assert_eq!(PQI_ADMIN_OQ_PI_ADDR.offset, p + 0x70);
        assert_eq!(PQI_ADMIN_QUEUE_PARAMS.offset, p + 0x78);
        assert_eq!(PQI_DEVICE_ERROR.offset, p + 0x80);
        assert_eq!(PQI_ERROR_DETAILS.offset, p + 0x88);
        assert_eq!(PQI_DEVICE_RESET.offset, p + 0x90);
        assert_eq!(PQI_POWER_ACTION.offset, p + 0x94);
    }

    #[test]
    fn fields() {
        let s = SisStatus(0x80 | 0x100);
        assert!(s.is_set(SisStatus::KERNEL_UP));
        assert!(!s.firmware_running());
        assert!(SisStatus(!0).firmware_running());
        let r = DeviceReset(0)
            .with(DeviceReset::RESET_TYPE, PQI_RESET_TYPE_HARD_RESET)
            .with(DeviceReset::RESET_ACTION, PQI_RESET_ACTION_RESET);
        assert_eq!(r.0, 0x23);
        let a = AdminQueueParams(0)
            .with(AdminQueueParams::IQ_ELEMENTS, 8)
            .with(AdminQueueParams::OQ_ELEMENTS, 20);
        assert_eq!(a.0, 8 | 20 << 8);
        assert_eq!(&PQI_DEVICE_SIGNATURE.to_le_bytes(), b"PQI DREG");
        assert_eq!(
            SisDoorbell(SIS_CMD_COMPLETE).get(SisDoorbell::CMD_COMPLETE),
            1
        );
    }
}
