//! The control path: the SIS handshake into PQI mode, the admin queue
//! pair, queue creation and deletion, the control queue group's
//! synchronous requests (BMIC/CISS discovery, events, the configuration
//! table), the event queue, the heartbeat, LUN reset and taking the
//! controller offline.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `pqi_pci_probe()` up to the first register write |
//! | [`Controller::handoff`] | `pqi_ctrl_init()` up to `sis_init_base_struct_addr()`: `pqi_force_sis_mode()` (or the kdump `sis_soft_reset()`), `sis_wait_for_ctrl_ready()`, `sis_get_ctrl_properties()`, `sis_get_pqi_capabilities()`, `sis_get_product_id()`, `pqi_calculate_io_resources()` |
//! | [`Controller::enter_pqi_mode`] | `sis_init_base_struct_addr()`, `pqi_wait_for_pqi_mode_ready()`, `pqi_save_ctrl_mode()`, `pqi_alloc_admin_queues()` + `pqi_create_admin_queues()` |
//! | [`Controller::report_device_capability`] | `pqi_report_device_capability()`, `pqi_validate_device_capability()`, `pqi_calculate_queue_resources()` |
//! | [`Controller::create_control_queues`] | `pqi_create_event_queue()` and queue group 0's RAID IQ and OQ |
//! | [`Controller::create_queue_group`], [`Controller::delete_queue_group`] | `pqi_create_queue_group()`; the PQI DELETE IQ/OQ functions |
//! | [`Controller::process_config_table`] | `pqi_process_config_table()`, `pqi_process_firmware_features()`, `pqi_config_table_update()` |
//! | [`Controller::start`] | `pqi_change_irq_mode()`, `pqi_start_heartbeat_timer()` |
//! | [`Controller::enable_events`] | `pqi_configure_events(true)` |
//! | [`Controller::report_luns`], [`Controller::identify_controller`], [`Controller::serial_number`], [`Controller::identify_physical_device`], [`Controller::inquiry`], [`Controller::set_diag_rescan`] | `pqi_report_phys_logical_luns()`, `pqi_get_ctrl_product_details()`, `pqi_get_ctrl_serial_number()`, `pqi_identify_physical_device()`, `pqi_scsi_inquiry()`, `pqi_set_diag_rescan()` |
//! | [`Controller::poll_events`], [`Controller::acknowledge_events`] | `pqi_process_event_intr()`, `pqi_event_worker()`, `pqi_acknowledge_event()` |
//! | [`Controller::heartbeat`] | `pqi_heartbeat_timer_handler()`, `pqi_check_ctrl_health()` |
//! | [`Controller::reset_lun`], [`Controller::abort`] | `pqi_device_reset()`, `pqi_lun_reset_with_retries()`, `pqi_lun_reset()`, `pqi_device_wait_for_pending_io()`, `pqi_eh_abort_handler()` |
//! | [`Controller::take_offline`] | `pqi_take_ctrl_offline()`, `sis_shutdown_ctrl()` |
//! | [`Controller::flush_cache`], [`Controller::shutdown`], [`Controller::revert_to_sis`] | `pqi_flush_cache()`, `pqi_shutdown()`, `pqi_revert_to_sis_mode()` |
//!
//! ## The control queue group
//!
//! Linux sends its synchronous requests (BMIC, REPORT LUNS, event
//! configuration, the configuration table update, LUN resets, event
//! acknowledgements) on queue group 0's RAID inbound queue, shared with
//! the I/O of that CPU under a spinlock. Here the controller owns a queue
//! group of its own (one inbound queue, one outbound queue, request ids
//! `0..CONTROL_IDS`), so the control path never touches a data queue's
//! memory. [`submit_raid`](Controller::submit_raid) /
//! [`submit_tmf`](Controller::submit_tmf) and
//! [`poll_control`](Controller::poll_control) are the sync pair; every
//! `async` request is a thin wrapper that submits and polls under one
//! labelled bound.

use core::time::Duration;

use hw::bytes::DmaBytes;
use hw::tags::TagSet;
use hw::time::{ms, s};
use hw::{
    Barrier, Bound, Clock, Diag, DmaBuffer, Hal, Instant, Mmio, PciKey, Reg, Segment, Sleep,
    lifecycle, log, wait,
};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::io::{
    CONTROL_IDS, Completion, Created, ErrorBuffer, Geometry, IoQueue, Nexus, Region, need_align,
    need_len,
};
use crate::queue::{self, Inbound, Outbound, PostError, control};
use crate::quirks::{self, Board};
use crate::regs::{
    AdminQueueParams, DeviceReset, PQI_ADMIN_IQ_CI_ADDR, PQI_ADMIN_IQ_ELEMENT_ARRAY_ADDR,
    PQI_ADMIN_IQ_PI_OFFSET, PQI_ADMIN_OQ_CI_OFFSET, PQI_ADMIN_OQ_ELEMENT_ARRAY_ADDR,
    PQI_ADMIN_OQ_PI_ADDR, PQI_ADMIN_QUEUE_PARAMS, PQI_CREATE_ADMIN_QUEUE_PAIR,
    PQI_DEVICE_REGISTERS_OFFSET, PQI_DEVICE_RESET, PQI_DEVICE_SIGNATURE,
    PQI_DEVICE_STATE_ALL_REGISTERS_READY, PQI_DEVICE_STATUS, PQI_DRIVER_SCRATCH_PQI_MODE,
    PQI_FUNCTION_AND_STATUS_CODE, PQI_LEGACY_INTX_MASK, PQI_LEGACY_INTX_MASK_CLEAR,
    PQI_LEGACY_INTX_MASK_SET, PQI_LEGACY_INTX_PENDING, PQI_LEGACY_INTX_STATUS,
    PQI_MAX_RESET_TIMEOUT, PQI_RESET_ACTION_COMPLETED, PQI_RESET_ACTION_RESET,
    PQI_RESET_TYPE_HARD_RESET, PQI_SIGNATURE, PQI_STATUS_IDLE, SIS_CLEAR_CTRL_TO_HOST_DOORBELL,
    SIS_CMD_GET_ADAPTER_PROPERTIES, SIS_CMD_GET_PQI_CAPABILITIES, SIS_CMD_INIT_BASE_STRUCT_ADDRESS,
    SIS_CMD_READY, SIS_CMD_STATUS_SUCCESS, SIS_CTRL_SHUTDOWN_REASON_CODE,
    SIS_CTRL_TO_HOST_DOORBELL, SIS_CTRL_TO_HOST_DOORBELL_CLEAR, SIS_DRIVER_SCRATCH,
    SIS_ENABLE_INTX, SIS_ENABLE_MSIX, SIS_FIRMWARE_STATUS, SIS_HOST_TO_CTRL_DOORBELL,
    SIS_INTERRUPT_MASK, SIS_MAILBOX, SIS_PQI_RESET_QUIESCE, SIS_PRODUCT_IDENTIFIER,
    SIS_REENABLE_SIS_MODE, SIS_SOFT_RESET, SIS_TRIGGER_SHUTDOWN, ShutdownReason, SisDoorbell,
    SisStatus,
};
use crate::wire::admin::{
    AdminRequest, AdminResponse, CapabilityError, DEVICE_CAPABILITY_BYTES, DeviceCapability,
    IoResources, PQI_IQ_PROPERTY_IS_AIO_QUEUE, PQI_MAX_TRANSFER_SIZE, PQI_MAX_TRANSFER_SIZE_KDUMP,
    QueueResources,
};
use crate::wire::bmic::{
    BMIC_IDENTIFY_CONTROLLER, BMIC_IDENTIFY_PHYSICAL_DEVICE, BMIC_SENSE_DIAG_OPTIONS,
    BMIC_SENSE_SUBSYSTEM_INFORMATION, BMIC_SET_DIAG_OPTIONS,
    CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2, CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_4, ControlCmd,
    IDENTIFY_CONTROLLER_BYTES, IDENTIFY_PHYSICAL_BYTES, IdentifyController, IdentifyPhysical,
    LunAddr, LunList, PQI_FETCH_PTRAID_DATA, REPORT_LUN_HEADER_BYTES, ReportFormat,
    SENSE_SUBSYSTEM_BYTES, SUBSYSTEM_SERIAL_OFFSET, physical_format,
};
use crate::wire::config_table::{
    ConfigTable, FEATURE_BYTES, Features, PQI_FIRMWARE_FEATURE_MAXIMUM, requested,
};
use crate::wire::error_info::synchronous_ok;
use crate::wire::iu::{
    EVENT_CONFIG_BYTES, EventResponse, FixedIu, Iu, PQI_EVENT_TYPE_AIO_STATE_CHANGE,
    PQI_EVENT_TYPE_LOGICAL_DEVICE, PQI_EVENT_TYPE_OFA, PathIu, RaidRequest, Response,
    SOP_TASK_MANAGEMENT_LUN_RESET, SUPPORTED_EVENTS, SgList, TmfRequest, TmfResult,
    config_table_update_iu, event_config_iu, event_index, route_events,
};
use crate::wire::sis::{BASE_STRUCT_BYTES, NotPqi, PqiCapabilities, SisProperties, base_struct};
use crate::wire::{
    ADMIN_IQ_ELEMENTS, ADMIN_OQ_ELEMENTS, EVENT_ELEMENT_BYTES, EVENT_QUEUE_ELEMENTS,
    OQ_ELEMENT_BYTES, PQI_REQUEST_IU_REPORT_VENDOR_EVENT_CONFIG,
    PQI_REQUEST_IU_SET_VENDOR_EVENT_CONFIG, PQI_REQUEST_IU_VENDOR_GENERAL,
    PQI_RESPONSE_IU_GENERAL_MANAGEMENT, PQI_RESPONSE_IU_RAID_PATH_IO_ERROR,
    PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS, PQI_RESPONSE_IU_TASK_MANAGEMENT,
    PQI_RESPONSE_IU_VENDOR_GENERAL,
};

pub use crate::queue::control::CONTROLLER_MEMORY;

/// `PQI_MAX_OUTSTANDING_REQUESTS_KDUMP`.
pub const PQI_MAX_OUTSTANDING_REQUESTS_KDUMP: u32 = 32;
/// The event queue's id (`next_oq_id++` first in `pqi_init_operational_queues()`).
pub const EVENT_OQ_ID: u16 = 1;
/// The control group's inbound queue id.
pub const CONTROL_IQ_ID: u16 = 1;
/// The control group's outbound queue id.
pub const CONTROL_OQ_ID: u16 = 2;

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `SIS_CTRL_KERNEL_UP` (`SIS_CTRL_READY_TIMEOUT_SECS` = 180 s,
    /// polled every `SIS_CTRL_READY_POLL_INTERVAL_MSECS` = 10 ms).
    pub sis_ready: Bound,
    /// A SIS mailbox command (`SIS_CMD_COMPLETE_TIMEOUT_SECS` = 30 s,
    /// `SIS_CMD_COMPLETE_POLL_INTERVAL_MSECS` = 10 ms).
    pub sis_command: Bound,
    /// The pause after masking interrupts and after writing the driver
    /// scratch or a doorbell bit (`usleep_range(1000, 2000)`).
    pub sis_settle: Duration,
    /// A doorbell bit to clear (`SIS_DOORBELL_BIT_CLEAR_TIMEOUT_SECS` =
    /// 30 s, `usleep_range(1000, 2000)`).
    pub sis_doorbell: Bound,
    /// After the kdump soft reset (`PQI_POST_RESET_DELAY_SECS` = 5 s).
    pub post_soft_reset: Duration,
    /// PQI mode ready (`PQI_MODE_READY_TIMEOUT_SECS` = 30 s, 1 ms).
    pub pqi_mode_ready: Bound,
    /// How often a PQI reset is looked at (`PQI_RESET_POLL_INTERVAL_MSECS`
    /// = 100 ms); its limit is the controller's `max_reset_timeout`
    /// ([`reset_bound`]).
    pub pqi_reset_poll: Duration,
    /// Admin queue pair creation (`PQI_ADMIN_QUEUE_CREATE_TIMEOUT_JIFFIES`
    /// = 1 s, 1 ms).
    pub admin_create: Bound,
    /// An admin response (`PQI_ADMIN_REQUEST_TIMEOUT_SECS` = 60 s, 1 ms).
    pub admin: Bound,
    /// A synchronous request's response. Linux waits without bound,
    /// checking the firmware every `PQI_WAIT_FOR_COMPLETION_IO_TIMEOUT_SECS`;
    /// the 180 s limit is this driver's (the SIS ready bound).
    pub request: Bound,
    /// How often a long wait reads the firmware status for a panic or a
    /// vanished device (`PQI_WAIT_FOR_COMPLETION_IO_TIMEOUT_SECS` = 10 s).
    pub health_check: Duration,
    /// Inbound queues to drain before a LUN reset (Linux: no bound; this
    /// driver's 60 s).
    pub inbound_drain: Bound,
    /// A LUN reset's TMF response (Linux: no bound, a health check every
    /// `PQI_LUN_RESET_POLL_COMPLETION_SECS`; this driver's 180 s).
    pub lun_reset: Bound,
    /// The timeout a TMF carries when the firmware honours it
    /// (`PQI_LUN_RESET_FIRMWARE_TIMEOUT_SECS` = 30 s).
    pub lun_reset_firmware: Duration,
    /// Between LUN reset attempts (`PQI_LUN_RESET_RETRY_INTERVAL_MSECS` = 10 s).
    pub lun_reset_retry: Duration,
    /// A LUN's outstanding commands after a successful reset
    /// (`PQI_LUN_RESET_PENDING_IO_TIMEOUT_MSECS` = 10 min).
    pub pending_io: Bound,
    /// The same after a failed reset
    /// (`PQI_LUN_RESET_FAILED_PENDING_IO_TIMEOUT_MSECS` = 2 min).
    pub pending_io_failed: Duration,
    /// Between heartbeat checks (`PQI_HEARTBEAT_TIMER_INTERVAL` = 10 s).
    pub heartbeat: Duration,
    /// Before rescanning after an event (`PQI_RESCAN_WORK_FOR_EVENT_DELAY`
    /// = 5 s): the caller's, reported in [`EventSummary`].
    pub event_rescan: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        sis_ready: Bound::new(s(180), ms(10)),
        sis_command: Bound::new(s(30), ms(10)),
        sis_settle: ms(1),
        sis_doorbell: Bound::new(s(30), ms(1)),
        post_soft_reset: s(5),
        pqi_mode_ready: Bound::new(s(30), ms(1)),
        pqi_reset_poll: ms(100),
        admin_create: Bound::new(s(1), ms(1)),
        admin: Bound::new(s(60), ms(1)),
        request: Bound::new(s(180), ms(1)),
        health_check: s(10),
        inbound_drain: Bound::new(s(60), ms(1)),
        lun_reset: Bound::new(s(180), ms(1)),
        lun_reset_firmware: s(30),
        lun_reset_retry: s(10),
        pending_io: Bound::new(s(600), ms(1)),
        pending_io_failed: s(120),
        heartbeat: s(10),
        event_rescan: s(5),
    };
}

/// `pqi_wait_for_pqi_reset_completion()`'s bound: `max_reset_timeout`
/// (100 ms units) looked at every `poll`.
#[must_use]
pub const fn reset_bound(max_reset_timeout: u16, poll: Duration) -> Bound {
    Bound::new(ms(max_reset_timeout as u64 * 100), poll)
}

/// Repeat counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// LUN reset attempts after the first (`PQI_LUN_RESET_RETRIES`).
    pub lun_reset: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self { lun_reset: 3 };
}

/// Who climbs the recovery ladder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// As Linux: [`Controller::reset_lun`] retries the TMF and waits for
    /// the LUN's commands; [`Controller::heartbeat`] takes the controller
    /// offline on a lockup.
    Linux,
    /// [`Controller::reset_lun`] sends one TMF and returns; the heartbeat
    /// reports a lockup and leaves [`Controller::take_offline`] to the
    /// caller.
    Manual,
}

/// The rung of the ladder a recovery step ended on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Recovered.
    Done,
    /// The LUN reset failed (`FAILED` to the SCSI error handler, which
    /// offlines the device; smartpqi has no host reset).
    DeviceFailed,
    /// Take the controller offline ([`Controller::take_offline`]) and
    /// fail everything outstanding ([`IoQueue::abandon`]).
    Offline(ShutdownReason),
}

impl core::fmt::Display for Escalation {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Done => f.write_str("recovered"),
            Self::DeviceFailed => f.write_str("device reset failed"),
            Self::Offline(r) => write!(f, "controller must go offline: {r}"),
        }
    }
}

/// How the controller interrupts (`enum pqi_irq_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrqMode {
    /// MSI-X, one vector per queue group (Linux's only mode at probe: no
    /// register traffic).
    Msix,
    /// Legacy INTx: [`Controller::start`] clears the INTx mask and asks
    /// the firmware for INTx (`pqi_change_irq_mode(IRQ_MODE_INTX)`).
    Intx,
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity.
    pub pci: PciKey,
    /// The `pqi_pci_id_table[]` row.
    pub board: Board,
    /// Bytes of BAR 0 the caller mapped (`pci_resource_len(pdev, 0)`):
    /// queue index registers the firmware places beyond it are refused.
    pub window: usize,
    /// The interrupt mode.
    pub irq: IrqMode,
    /// Firmware features to request when supported. Linux requests every
    /// row of its table ([`Features::LINUX`]); the default leaves out the
    /// three whose host side this driver does not implement (online
    /// firmware activation, the soft reset handshake, controller logging).
    pub features: Features,
    /// Watch the heartbeat (`!pqi_disable_heartbeat`).
    pub heartbeat: bool,
    /// Tell the firmware to shut down when going offline
    /// (`!pqi_disable_ctrl_shutdown`).
    pub ctrl_shutdown: bool,
    /// Soft-reset the controller instead of forcing SIS mode (`reset_devices`).
    pub reset_devices: bool,
    /// Kdump limits: 32 outstanding requests, 512 KiB transfers.
    pub kdump: bool,
    /// Who climbs the recovery ladder.
    pub recovery: Recovery,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The repeat counts.
    pub retries: Retries,
}

/// The firmware features this driver implements the host side of.
pub const SUPPORTED_FEATURES: Features = Features(
    Features::LINUX.0
        & !Features::OFA.0
        & !Features::SOFT_RESET_HANDSHAKE.0
        & !Features::CTRL_LOGGING.0,
);

impl Config {
    /// Linux's defaults for a PCI function with BAR 0 of `window` bytes:
    /// its `pqi_pci_id_table[]` row (wildcard included), MSI-X, heartbeat
    /// and controller shutdown on, the Linux ladder. `None` if Linux
    /// would not bind.
    #[must_use]
    pub fn for_pci(key: PciKey, window: usize) -> Option<Self> {
        quirks::board_for(key, true).map(|board| Self {
            pci: key,
            board,
            window,
            irq: IrqMode::Msix,
            features: SUPPORTED_FEATURES,
            heartbeat: true,
            ctrl_shutdown: true,
            reset_devices: false,
            kdump: false,
            recovery: Recovery::Linux,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        })
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; the hardware has only been read.
    New,
    /// SIS mode, firmware up, properties and capabilities read.
    Sis,
    /// PQI mode with the admin queue pair.
    Pqi,
    /// The control group and event queue exist: data groups may be created.
    Configured,
    /// Heartbeat watched, events flowing.
    Running,
    /// Shut down or back in SIS mode.
    Stopped,
    /// Taken offline (`pqi_take_ctrl_offline()`).
    Offline {
        /// Why.
        reason: ShutdownReason,
    },
    /// A step failed or the device left.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Sis => Handoff,
        Pqi => Reset,
        Configured => Configured,
        Running => Running,
        Stopped => Stopped,
        Offline => Failed,
        Failed => Failed,
    }
}

/// What the driver learnt from the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// The SIS firmware status at attach.
    pub status: SisStatus,
    /// `SIS_CMD_GET_ADAPTER_PROPERTIES`.
    pub properties: SisProperties,
    /// `SIS_CMD_GET_PQI_CAPABILITIES`.
    pub caps: PqiCapabilities,
    /// `product_id`.
    pub product_id: u8,
    /// `product_revision`.
    pub product_revision: u8,
    /// `max_outstanding_requests` after the kdump cap.
    pub max_outstanding: u32,
    /// `pqi_calculate_io_resources()`.
    pub io: IoResources,
    /// The PQI device capability.
    pub capability: DeviceCapability,
    /// `pqi_calculate_queue_resources()`.
    pub queues: QueueResources,
    /// The configuration table's sections.
    pub table: ConfigTable,
    /// Firmware features enabled.
    pub features: Features,
    /// Elements of the error buffer the firmware was given.
    pub error_elements: u32,
}

/// The pair of numbers the heartbeat compares.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Beat {
    /// Interrupts (or completions) that did work, as the caller counts them.
    pub activity: u32,
    /// The firmware's heartbeat counter.
    pub counter: u32,
}

/// `pqi_heartbeat_timer_handler()`'s verdict: alive unless neither the
/// activity nor the counter moved since the last look.
#[must_use]
pub const fn heartbeat_alive(prev: Beat, now: Beat) -> bool {
    prev.activity != now.activity || prev.counter != now.counter
}

/// A heartbeat check's result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Heartbeat {
    /// Alive; look again at `next`.
    Alive {
        /// When.
        next: Instant,
    },
    /// Locked up (no heartbeat, or the firmware panicked). With
    /// [`Recovery::Linux`] the controller has been taken offline.
    Lockup(ShutdownReason),
    /// No heartbeat section, or watching is disabled.
    Off,
}

/// What [`Controller::poll_events`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EventSummary {
    /// Events read off the queue.
    pub events: u32,
    /// Events pending acknowledgement ([`Controller::acknowledge_events`]).
    pub pending: u32,
    /// Rescan the devices ([`Timeouts::event_rescan`] from now).
    pub rescan: bool,
    /// A logical device event: rescan volumes (`pqi_mark_volumes_for_rescan()`).
    pub logical: bool,
    /// An AIO state change: RAID bypass off for every device
    /// (`pqi_disable_raid_bypass()`).
    pub aio_state: bool,
    /// An online firmware activation event (not supported: left
    /// unacknowledged).
    pub ofa: bool,
}

/// An interrupt, as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `pqi_is_valid_irq()`: this controller's interrupt.
    pub valid: bool,
    /// The INTx status register read all ones.
    pub gone: bool,
}

/// The interrupt context's handle.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    mode: IrqMode,
}

impl<M: Mmio> IrqHandle<M> {
    /// `pqi_is_valid_irq()`: under MSI-X every vector is valid; under
    /// INTx, `legacy_intx_status` says. Reaping is the owner's: the
    /// queue of the vector ([`IoQueue::completions`]), and on vector 0
    /// the events ([`Controller::on_irq`]).
    #[inline]
    pub fn take_irq(&self) -> Irq {
        match self.mode {
            IrqMode::Msix => Irq {
                valid: true,
                gone: false,
            },
            IrqMode::Intx => {
                let st: u32 = self.regs.read(PQI_LEGACY_INTX_STATUS);
                if st == u32::MAX {
                    return Irq {
                        valid: false,
                        gone: true,
                    };
                }
                Irq {
                    valid: st & PQI_LEGACY_INTX_PENDING != 0,
                    gone: false,
                }
            }
        }
    }
}

/// `struct bmic_flush_cache`'s `shutdown_event`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlushEvent {
    /// `NONE_CACHE_FLUSH_ONLY`.
    None = 0,
    /// `SHUTDOWN`.
    Shutdown = 1,
    /// `HIBERNATE`.
    Hibernate = 2,
    /// `SUSPEND`.
    Suspend = 3,
    /// `RESTART`.
    Restart = 4,
}

/// `sizeof(struct bmic_flush_cache)`.
pub const FLUSH_CACHE_BYTES: usize = 32;

/// The SmartPQI controller. See the [module docs](self).
pub struct Controller<M, D> {
    regs: M,
    mem: D,
    cfg: Config,
    state: State,
    detected: Detected,
    admin_iq: Inbound,
    admin_oq: Outbound,
    ctl_iq: Inbound,
    ctl_oq: Outbound,
    events: Outbound,
    ctl_tags: TagSet<u8>,
    next_iq: u16,
    next_oq: u16,
    beat: Option<Beat>,
    pending: [Option<EventResponse>; SUPPORTED_EVENTS.len()],
    intx: bool,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach. Reads the SIS firmware status; writes nothing. `mem` is the
    /// controller's own memory ([`CONTROLLER_MEMORY`] bytes, 64-byte
    /// aligned): the admin queue pair, the base struct, the control group
    /// and the event queue.
    pub fn new(regs: M, mem: D, cfg: Config) -> Result<Self> {
        need_len(&mem, CONTROLLER_MEMORY)?;
        need_align(&mem, 64)?;
        let status: SisStatus = regs.read(SIS_FIRMWARE_STATUS);
        if status.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(Self {
            regs,
            mem,
            cfg,
            state: State::New,
            detected: Detected {
                status,
                ..Detected::default()
            },
            admin_iq: queue::admin_iq(),
            admin_oq: queue::admin_oq(),
            ctl_iq: queue::control_iq(),
            ctl_oq: queue::control_oq(),
            events: queue::event_oq(),
            ctl_tags: TagSet::with_count(u32::from(CONTROL_IDS)),
            next_iq: CONTROL_IQ_ID + 1,
            next_oq: CONTROL_OQ_ID + 1,
            beat: None,
            pending: [None; SUPPORTED_EVENTS.len()],
            intx: false,
        })
    }

    /// Give back the controller memory.
    pub fn into_buffer(self) -> D {
        self.mem
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// What the controller told us.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The register handle.
    #[must_use]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// A clone of the register handle, for an [`IoQueue`].
    #[must_use]
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// The interrupt context's handle.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            mode: self.cfg.irq,
        }
    }

    /// The SIS firmware status.
    #[inline]
    #[must_use]
    pub fn sis_status(&self) -> SisStatus {
        self.regs.read(SIS_FIRMWARE_STATUS)
    }

    /// What an [`IoQueue`] needs: Linux's queue geometry
    /// (`pqi_calculate_queue_resources()`) and whether AIO IUs carry the
    /// LUN. Valid after [`report_device_capability`](Self::report_device_capability).
    #[must_use]
    pub fn geometry(&self) -> Geometry {
        let q = self.detected.queues;
        Geometry {
            iq_elements: u32::from(q.iq_elements),
            oq_elements: u32::from(q.oq_elements),
            max_sg_per_iu: q.max_sg_per_iu,
            multi_lun: self
                .detected
                .features
                .contains(Features::MULTI_LUN_DEVICE_SUPPORT),
        }
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        e
    }

    fn require(&self, ok: bool) -> Result<()> {
        if ok {
            Ok(())
        } else {
            Err(Invalid::State { state: self.state }.into())
        }
    }

    /// `sis_is_firmware_running()` as a result: `Gone` for an all-ones
    /// status, the panic code for `SIS_CTRL_KERNEL_PANIC`.
    fn check_running(&self) -> Result<()> {
        let s = self.sis_status();
        if s.is_all_ones() {
            Err(Error::Gone)
        } else if s.is_set(SisStatus::KERNEL_PANIC) {
            Err(self.panic())
        } else {
            Ok(())
        }
    }

    fn panic(&self) -> Error {
        Fault::KernelPanic {
            code: self.regs.read(SIS_MAILBOX.at(7, 4)),
        }
        .into()
    }

    // ----------------------------------------------------------------------
    // SIS
    // ----------------------------------------------------------------------

    /// `sis_send_sync_cmd()`: `cmd` and mailboxes 1..=4 in, doorbell,
    /// wait for `SIS_CMD_COMPLETE`, mailboxes 0..=5 out (0 must be
    /// `SIS_CMD_STATUS_SUCCESS`). Fences before the doorbell so a command
    /// that hands memory over (the base struct) publishes it.
    async fn sis_command<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        cmd: u32,
        params: [u32; 6],
    ) -> Result<[u32; 6]> {
        let t = self.cfg.timeouts;
        let mb = |i: usize| SIS_MAILBOX.at(i, 4);
        self.regs.write(mb(0), cmd);
        for (i, p) in params.iter().enumerate().take(5).skip(1) {
            self.regs.write(mb(i), *p);
        }
        self.regs.write(
            SIS_CTRL_TO_HOST_DOORBELL_CLEAR,
            SIS_CLEAR_CTRL_TO_HOST_DOORBELL,
        );
        self.regs.write(SIS_INTERRUPT_MASK, u32::MAX);
        hal.sleep(t.sis_settle).await;
        let _flush: u32 = self.regs.read(SIS_INTERRUPT_MASK);
        hal.fence(hw::Fence::DmaWrite);
        self.regs.write(SIS_HOST_TO_CTRL_DOORBELL, SIS_CMD_READY);
        wait::bit(
            hal,
            Wait::SisCommand { cmd },
            &self.regs,
            SIS_CTRL_TO_HOST_DOORBELL,
            SisDoorbell::CMD_COMPLETE,
            true,
            t.sis_command,
        )
        .await?;
        let status: u32 = self.regs.read(mb(0));
        if status == u32::MAX {
            return Err(Error::Gone);
        }
        if status != SIS_CMD_STATUS_SUCCESS {
            log!(
                hal,
                Error,
                "SIS command failed for command {cmd:#x}: status = {status:#x}"
            );
            return Err(Fault::SisCommand { cmd, status }.into());
        }
        let mut out = [0u32; 6];
        out[0] = status;
        for (i, o) in out.iter_mut().enumerate().skip(1) {
            *o = self.regs.read(mb(i));
        }
        Ok(out)
    }

    /// `sis_set_doorbell_bit()`: write `bit`, wait for the firmware to
    /// clear it, failing on a firmware panic.
    async fn sis_doorbell<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, bit: u32) -> Result<()> {
        let t = self.cfg.timeouts;
        self.regs.write(SIS_HOST_TO_CTRL_DOORBELL, bit);
        hal.sleep(t.sis_settle).await;
        let regs = &self.regs;
        wait::until(hal, Wait::SisDoorbell { bit }, t.sis_doorbell, || {
            let d: u32 = regs.read(SIS_HOST_TO_CTRL_DOORBELL);
            if d == u32::MAX {
                return Some(Err(Error::Gone));
            }
            if d & bit == 0 {
                return Some(Ok(()));
            }
            let s: SisStatus = regs.read(SIS_FIRMWARE_STATUS);
            if s.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            if s.is_set(SisStatus::KERNEL_PANIC) {
                return Some(Err(Fault::KernelPanic {
                    code: regs.read(SIS_MAILBOX.at(7, 4)),
                }
                .into()));
            }
            None
        })
        .await?
    }

    /// `pqi_save_ctrl_mode()`: note in the driver scratch register whether
    /// the controller is in PQI mode.
    async fn save_mode<H: Sleep + ?Sized>(&mut self, hal: &H, pqi: bool) -> Result<()> {
        let s: u32 = self.regs.read(SIS_DRIVER_SCRATCH);
        if s == u32::MAX {
            return Err(Error::Gone);
        }
        let v = if pqi {
            s | PQI_DRIVER_SCRATCH_PQI_MODE
        } else {
            s & !PQI_DRIVER_SCRATCH_PQI_MODE
        };
        self.regs.write(SIS_DRIVER_SCRATCH, v);
        hal.sleep(self.cfg.timeouts.sis_settle).await;
        Ok(())
    }

    /// `sis_wait_for_ctrl_ready()`: `SIS_CTRL_KERNEL_UP`, failing on a
    /// panic. A status of all ones is waited through, as Linux does; if the
    /// bound runs out on one, the device is `Gone`.
    async fn wait_ready<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let regs = &self.regs;
        let mut last = SisStatus(0);
        let r = wait::until(hal, Wait::SisReady, self.cfg.timeouts.sis_ready, || {
            let s: SisStatus = regs.read(SIS_FIRMWARE_STATUS);
            last = s;
            if s.is_all_ones() {
                return None;
            }
            if s.is_set(SisStatus::KERNEL_PANIC) {
                return Some(Err(Error::from(Fault::KernelPanic {
                    code: regs.read(SIS_MAILBOX.at(7, 4)),
                })));
            }
            s.is_set(SisStatus::KERNEL_UP).then_some(Ok(()))
        })
        .await;
        match r {
            Ok(r) => r,
            Err(_) if last.is_all_ones() => Err(Error::Gone),
            Err(w) => {
                log!(hal, Error, "controller not ready");
                Err(w.into())
            }
        }
    }

    /// `pqi_handoff`: Linux's `pqi_ctrl_init()` from its start to the
    /// sizing: force SIS mode (or soft-reset with
    /// [`Config::reset_devices`]), wait for the firmware, check it speaks
    /// PQI, read its capabilities and product id, size the I/O limits.
    pub async fn handoff<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.require(matches!(self.state, State::New | State::Stopped))?;
        match self.handoff_inner(hal).await {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Sis);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn handoff_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.cfg.reset_devices {
            // linux: sis_soft_reset(); ssleep(PQI_POST_RESET_DELAY_SECS)
            self.regs.write(SIS_HOST_TO_CTRL_DOORBELL, SIS_SOFT_RESET);
            hal.sleep(self.cfg.timeouts.post_soft_reset).await;
        } else {
            self.force_sis_mode(hal).await?;
        }
        self.wait_ready(hal).await?;
        let mb = self
            .sis_command(hal, SIS_CMD_GET_ADAPTER_PROPERTIES, [0; 6])
            .await?;
        let p = SisProperties::from_mailboxes(&mb);
        match p.check() {
            Ok(()) => {}
            Err(NotPqi::NoExtendedProperties) => {
                return Err(Unsupported::ExtendedProperties {
                    properties: p.properties,
                }
                .into());
            }
            Err(NotPqi::NoPqiMode) => {
                return Err(Unsupported::PqiMode {
                    extended: p.extended,
                }
                .into());
            }
        }
        self.detected.properties = p;
        let mb = self
            .sis_command(hal, SIS_CMD_GET_PQI_CAPABILITIES, [0; 6])
            .await?;
        let caps = PqiCapabilities::from_mailboxes(&mb);
        self.detected.caps = caps;
        let id: u32 = self.regs.read(SIS_PRODUCT_IDENTIFIER);
        self.detected.product_id = id as u8;
        self.detected.product_revision = (id >> 8) as u8;
        let max = if self.cfg.kdump {
            caps.max_outstanding_requests
                .min(PQI_MAX_OUTSTANDING_REQUESTS_KDUMP)
        } else {
            caps.max_outstanding_requests
        };
        self.detected.max_outstanding = max;
        let cap = if self.cfg.kdump {
            PQI_MAX_TRANSFER_SIZE_KDUMP
        } else {
            PQI_MAX_TRANSFER_SIZE
        };
        self.detected.io = IoResources::of(caps.max_sg_entries, caps.max_transfer_size, max, cap);
        log!(
            hal,
            Info,
            "SIS ready: product {:#x} rev {}, {} requests, {} SGs",
            self.detected.product_id,
            self.detected.product_revision,
            max,
            self.detected.io.sg_tablesize
        );
        Ok(())
    }

    /// `pqi_force_sis_mode()`.
    async fn force_sis_mode<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let s = self.sis_status();
        if s.is_all_ones() {
            return Err(Error::Gone);
        }
        if s.is_set(SisStatus::KERNEL_PANIC) {
            return Err(self.panic());
        }
        let scratch: u32 = self.regs.read(SIS_DRIVER_SCRATCH);
        if scratch == u32::MAX {
            return Err(Error::Gone);
        }
        if scratch & PQI_DRIVER_SCRATCH_PQI_MODE == 0 {
            return Ok(());
        }
        if s.is_set(SisStatus::KERNEL_UP) {
            return self.save_mode(hal, false).await;
        }
        log!(
            hal,
            Info,
            "controller left in PQI mode: reverting to SIS mode"
        );
        self.revert(hal).await
    }

    /// `pqi_revert_to_sis_mode()`: interrupts off, PQI reset, SIS mode
    /// re-enabled, noted in the scratch register.
    async fn revert<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.irq_mode_none();
        self.pqi_reset(hal).await?;
        self.sis_doorbell(hal, SIS_REENABLE_SIS_MODE).await?;
        self.save_mode(hal, false).await
    }

    /// `pqi_revert_to_sis_mode()` from a running controller (Linux's
    /// `pqi_remove_ctrl()` with PQI mode enabled): every queue is gone
    /// with the reset.
    pub async fn revert_to_sis<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        match self.revert(hal).await {
            Ok(()) => {
                self.forget_queues();
                lifecycle::enter(hal, &mut self.state, State::Stopped);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    /// `pqi_change_irq_mode(IRQ_MODE_NONE)` from INTx.
    fn irq_mode_none(&mut self) {
        if self.intx {
            self.regs
                .write(PQI_LEGACY_INTX_MASK_SET, PQI_LEGACY_INTX_MASK);
            self.intx = false;
        }
    }

    /// `pqi_reset()`: quiesce if the firmware supports it, then a hard
    /// reset through `device_reset`, waited for within the controller's
    /// own `max_reset_timeout`.
    pub async fn pqi_reset<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.detected.properties.reset_quiesce() {
            self.sis_doorbell(hal, SIS_PQI_RESET_QUIESCE).await?;
        }
        let r = DeviceReset(0)
            .with(DeviceReset::RESET_TYPE, PQI_RESET_TYPE_HARD_RESET)
            .with(DeviceReset::RESET_ACTION, PQI_RESET_ACTION_RESET);
        self.regs.write(PQI_DEVICE_RESET, r);
        let units: u16 = self.regs.read(PQI_MAX_RESET_TIMEOUT);
        let regs = &self.regs;
        wait::until(
            hal,
            Wait::PqiReset,
            reset_bound(units, self.cfg.timeouts.pqi_reset_poll),
            || {
                let r: DeviceReset = regs.read(PQI_DEVICE_RESET);
                if r.is_all_ones() {
                    return Some(Err(Error::Gone));
                }
                if r.get(DeviceReset::RESET_ACTION) == PQI_RESET_ACTION_COMPLETED {
                    return Some(Ok(()));
                }
                let s: SisStatus = regs.read(SIS_FIRMWARE_STATUS);
                if !s.is_all_ones() && s.is_set(SisStatus::KERNEL_PANIC) {
                    return Some(Err(Error::from(Fault::KernelPanic {
                        code: regs.read(SIS_MAILBOX.at(7, 4)),
                    })));
                }
                None
            },
        )
        .await?
    }

    // ----------------------------------------------------------------------
    // PQI mode and the admin queue pair
    // ----------------------------------------------------------------------

    /// `sis_init_base_struct_addr()` and what follows it in
    /// `pqi_ctrl_init()`: hand the firmware the base struct (the error
    /// buffer's address and element count), wait for PQI mode, note it,
    /// and create the admin queue pair.
    pub async fn enter_pqi_mode<H: Hal + ?Sized, E: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
    ) -> Result<()> {
        self.require(self.state == State::Sis)?;
        let n = errors.elements();
        if n > self.detected.max_outstanding {
            return Err(Invalid::RequestIds {
                first: 0,
                slots: n,
                max: self.detected.max_outstanding,
            }
            .into());
        }
        match self.enter_inner(hal, errors).await {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Pqi);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn enter_inner<H: Hal + ?Sized, E: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
    ) -> Result<()> {
        let bs = base_struct(errors.bus_addr().0, errors.elements());
        self.mem.write_bytes(control::BASE_STRUCT, &bs);
        self.mem
            .sync_for_device(control::BASE_STRUCT, BASE_STRUCT_BYTES);
        let addr = self.mem.bus_addr().0 + control::BASE_STRUCT as u64;
        let mut p = [0u32; 6];
        p[1] = addr as u32;
        p[2] = (addr >> 32) as u32;
        p[3] = BASE_STRUCT_BYTES as u32;
        self.sis_command(hal, SIS_CMD_INIT_BASE_STRUCT_ADDRESS, p)
            .await?;
        self.wait_pqi_ready(hal).await?;
        self.save_mode(hal, true).await?;
        self.detected.error_elements = errors.elements();
        self.create_admin_queues(hal).await?;
        log!(hal, Info, "PQI mode, admin queues created");
        Ok(())
    }

    /// `pqi_wait_for_pqi_mode_ready()`: the signature, then IDLE, then
    /// ALL_REGISTERS_READY, under one bound.
    async fn wait_pqi_ready<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let regs = &self.regs;
        let mut phase = 0u8;
        wait::until(
            hal,
            Wait::PqiReady,
            self.cfg.timeouts.pqi_mode_ready,
            || {
                loop {
                    match phase {
                        0 => {
                            let sig: u64 = regs.read(PQI_SIGNATURE);
                            if sig == u64::MAX {
                                return Some(Err(Error::Gone));
                            }
                            if sig != PQI_DEVICE_SIGNATURE {
                                return None;
                            }
                            phase = 1;
                        }
                        1 => {
                            let st: u8 = regs.read(PQI_FUNCTION_AND_STATUS_CODE);
                            if st == u8::MAX {
                                return Some(Err(Error::Gone));
                            }
                            if st != PQI_STATUS_IDLE {
                                return None;
                            }
                            phase = 2;
                        }
                        _ => {
                            let ds: u32 = regs.read(PQI_DEVICE_STATUS);
                            if ds == u32::MAX {
                                return Some(Err(Error::Gone));
                            }
                            return (ds == PQI_DEVICE_STATE_ALL_REGISTERS_READY).then_some(Ok(()));
                        }
                    }
                }
            },
        )
        .await?
    }

    /// A queue index register at `offset` from the PQI registers, inside
    /// the BAR window.
    fn index_reg(&self, offset: u64) -> Result<Reg<u32>> {
        if offset == u64::MAX {
            return Err(Error::Gone);
        }
        let abs = (PQI_DEVICE_REGISTERS_OFFSET as u64).checked_add(offset);
        match abs {
            Some(a) if a % 4 == 0 && a + 4 <= self.cfg.window as u64 => Ok(Reg::new(a as usize)),
            _ => Err(Fault::IndexOffset { offset }.into()),
        }
    }

    /// `pqi_create_admin_queues()`: zeroed admin memory, its addresses in
    /// the PQI registers, CREATE ADMIN QUEUE PAIR, the index registers the
    /// firmware reports.
    async fn create_admin_queues<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.mem.zero(control::ADMIN_IQ, control::BASE_STRUCT);
        self.mem
            .sync_for_device(control::ADMIN_IQ, control::BASE_STRUCT);
        self.admin_iq = queue::admin_iq();
        self.admin_oq = queue::admin_oq();
        let b = self.mem.bus_addr().0;
        self.regs.write(
            PQI_ADMIN_IQ_ELEMENT_ARRAY_ADDR,
            b + control::ADMIN_IQ as u64,
        );
        self.regs.write(
            PQI_ADMIN_OQ_ELEMENT_ARRAY_ADDR,
            b + control::ADMIN_OQ as u64,
        );
        self.regs
            .write(PQI_ADMIN_IQ_CI_ADDR, b + control::ADMIN_IQ_CI as u64);
        self.regs
            .write(PQI_ADMIN_OQ_PI_ADDR, b + control::ADMIN_OQ_PI as u64);
        self.regs.write(
            PQI_ADMIN_QUEUE_PARAMS,
            AdminQueueParams(0)
                .with(AdminQueueParams::IQ_ELEMENTS, ADMIN_IQ_ELEMENTS)
                .with(AdminQueueParams::OQ_ELEMENTS, ADMIN_OQ_ELEMENTS),
        );
        hal.fence(hw::Fence::DmaWrite);
        self.regs
            .write(PQI_FUNCTION_AND_STATUS_CODE, PQI_CREATE_ADMIN_QUEUE_PAIR);
        let regs = &self.regs;
        wait::until(
            hal,
            Wait::AdminCreate,
            self.cfg.timeouts.admin_create,
            || {
                let st: u8 = regs.read(PQI_FUNCTION_AND_STATUS_CODE);
                if st == u8::MAX {
                    return Some(Err(Error::Gone));
                }
                (st == PQI_STATUS_IDLE).then_some(Ok(()))
            },
        )
        .await??;
        let iq: u64 = self.regs.read(PQI_ADMIN_IQ_PI_OFFSET);
        let oq: u64 = self.regs.read(PQI_ADMIN_OQ_CI_OFFSET);
        let iq = self.index_reg(iq)?;
        let oq = self.index_reg(oq)?;
        self.admin_iq.created(iq);
        self.admin_oq.created(oq);
        Ok(())
    }

    /// One general admin request and its validated response
    /// (`pqi_submit_admin_request_synchronous()`).
    pub async fn admin<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        req: &AdminRequest,
    ) -> Result<AdminResponse> {
        let function = req.function();
        let iu = FixedIu {
            bytes: req.encode(),
            len: 64,
        };
        match self.admin_iq.post(&mut self.mem, &iu) {
            Ok(_) => {}
            Err(PostError::Full) => return Err(Invalid::Busy.into()),
            Err(PostError::BadConsumer(ci)) => {
                return Err(Fault::ConsumerIndex {
                    ci,
                    elements: ADMIN_IQ_ELEMENTS,
                }
                .into());
            }
        }
        self.admin_iq.ring(hal, &self.regs);
        let (oq, mem, regs) = (&self.admin_oq, &self.mem, &self.regs);
        let pi = wait::until(
            hal,
            Wait::Admin { function },
            self.cfg.timeouts.admin,
            || {
                match oq.producer(hal, mem) {
                    Err(pi) => {
                        return Some(Err(Error::from(Fault::ProducerIndex {
                            pi,
                            elements: ADMIN_OQ_ELEMENTS,
                        })));
                    }
                    Ok(pi) if pi != oq.ci() => return Some(Ok(pi)),
                    Ok(_) => {}
                }
                let s: SisStatus = regs.read(SIS_FIRMWARE_STATUS);
                if s.is_all_ones() {
                    return Some(Err(Error::Gone));
                }
                if s.is_set(SisStatus::KERNEL_PANIC) {
                    return Some(Err(Fault::KernelPanic {
                        code: regs.read(SIS_MAILBOX.at(7, 4)),
                    }
                    .into()));
                }
                None
            },
        )
        .await??;
        let Some(at) = self.admin_oq.next(&self.mem, pi) else {
            return Err(Fault::UnexpectedIu { iu: 0 }.into());
        };
        let r = AdminResponse::parse(&Region {
            d: &self.mem,
            at,
            len: 64,
        });
        self.admin_oq.release(&self.regs);
        if !r.valid_for(function) {
            return Err(Fault::Admin {
                function,
                status: r.status,
            }
            .into());
        }
        Ok(r)
    }

    /// `pqi_report_device_capability()` into `buf` (576 bytes), then
    /// `pqi_validate_device_capability()` and the queue geometry.
    pub async fn report_device_capability<H: Hal + ?Sized, B: DmaBuffer>(
        &mut self,
        hal: &H,
        buf: &mut B,
    ) -> Result<DeviceCapability> {
        self.require(self.state == State::Pqi)?;
        need_len(buf, DEVICE_CAPABILITY_BYTES)?;
        buf.zero(0, DEVICE_CAPABILITY_BYTES);
        buf.sync_for_device(0, DEVICE_CAPABILITY_BYTES);
        let req = AdminRequest::ReportDeviceCapability {
            buffer: Segment::new(buf.bus_addr(), DEVICE_CAPABILITY_BYTES as u32),
        };
        if let Err(e) = self.admin(hal, &req).await {
            return Err(self.fail(hal, e));
        }
        buf.sync_for_cpu(0, DEVICE_CAPABILITY_BYTES);
        let c = DeviceCapability::parse(&DmaBytes(&*buf));
        if let Err(e) = c.validate() {
            let u = match e {
                CapabilityError::IqElementLength(n) => Unsupported::IqElementLength(n),
                CapabilityError::OqElementLength(n) => Unsupported::OqElementLength(n),
                CapabilityError::InboundIuLength(n) => Unsupported::InboundIuLength(n),
                CapabilityError::NoInboundSpanning => Unsupported::InboundSpanning,
                CapabilityError::OutboundSpanning => Unsupported::OutboundSpanning,
            };
            log!(hal, Error, "{u}");
            return Err(self.fail(hal, u.into()));
        }
        self.detected.capability = c;
        self.detected.queues = QueueResources::of(&c);
        Ok(c)
    }

    fn check_elements(&self, iq: u32, oq: u32) -> Result<()> {
        let c = &self.detected.capability;
        if iq > u32::from(c.max_elements_per_iq) {
            return Err(Invalid::Elements {
                have: iq,
                max: u32::from(c.max_elements_per_iq),
            }
            .into());
        }
        if oq > u32::from(c.max_elements_per_oq) {
            return Err(Invalid::Elements {
                have: oq,
                max: u32::from(c.max_elements_per_oq),
            }
            .into());
        }
        Ok(())
    }

    /// `pqi_create_event_queue()` and the control group's queues: the
    /// event OQ (id 1, vector 0, 32 elements of 32 bytes), the control IQ
    /// (id 1) and OQ (id 2, vector 0).
    pub async fn create_control_queues<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.require(self.state == State::Pqi && self.detected.capability.max_inbound_queues > 0)?;
        self.check_elements(control::CONTROL_IQ_ELEMENTS, EVENT_QUEUE_ELEMENTS)?;
        let from = control::CONTROL_IQ;
        self.mem.zero(from, CONTROLLER_MEMORY - from);
        self.mem.sync_for_device(from, CONTROLLER_MEMORY - from);
        let b = self.mem.bus_addr().0;
        let r = async {
            let ev = self
                .admin(
                    hal,
                    &AdminRequest::CreateOq {
                        id: EVENT_OQ_ID,
                        elements: b + control::EVENT_OQ as u64,
                        pi: b + control::EVENT_OQ_PI as u64,
                        count: EVENT_QUEUE_ELEMENTS as u16,
                        element_bytes: EVENT_ELEMENT_BYTES as u16,
                        int_msg_num: 0,
                    },
                )
                .await?;
            let ev = self.index_reg(ev.index_offset)?;
            self.events = queue::event_oq();
            self.events.created(ev);
            let iq = self
                .admin(
                    hal,
                    &AdminRequest::CreateIq {
                        id: CONTROL_IQ_ID,
                        elements: b + control::CONTROL_IQ as u64,
                        ci: b + control::CONTROL_IQ_CI as u64,
                        count: control::CONTROL_IQ_ELEMENTS as u16,
                    },
                )
                .await?;
            let iq = self.index_reg(iq.index_offset)?;
            self.ctl_iq = queue::control_iq();
            self.ctl_iq.created(iq);
            let oq = self
                .admin(
                    hal,
                    &AdminRequest::CreateOq {
                        id: CONTROL_OQ_ID,
                        elements: b + control::CONTROL_OQ as u64,
                        pi: b + control::CONTROL_OQ_PI as u64,
                        count: control::CONTROL_OQ_ELEMENTS as u16,
                        element_bytes: OQ_ELEMENT_BYTES as u16,
                        int_msg_num: 0,
                    },
                )
                .await?;
            let oq = self.index_reg(oq.index_offset)?;
            self.ctl_oq = queue::control_oq();
            self.ctl_oq.created(oq);
            Ok::<(), Error>(())
        }
        .await;
        match r {
            Ok(()) => {
                self.ctl_tags = TagSet::with_count(u32::from(CONTROL_IDS));
                self.next_iq = CONTROL_IQ_ID + 1;
                self.next_oq = CONTROL_OQ_ID + 1;
                lifecycle::enter(hal, &mut self.state, State::Configured);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    /// `pqi_create_queue_group()` for `q`: its RAID IQ, its AIO IQ
    /// (marked `PQI_IQ_PROPERTY_IS_AIO_QUEUE`) and its OQ on `q`'s vector,
    /// with the next free queue ids.
    pub async fn create_queue_group<H: Hal + ?Sized, QM: Mmio, QD: DmaBuffer>(
        &mut self,
        hal: &H,
        q: &mut IoQueue<QM, QD>,
    ) -> Result<Created> {
        self.require(matches!(self.state, State::Configured | State::Running))?;
        if q.created().is_some() {
            return Err(Invalid::State { state: self.state }.into());
        }
        let l = *q.layout();
        self.check_elements(l.iq_elements, l.oq_elements)?;
        let end = u32::from(q.first_id()) + l.slots;
        if q.first_id() < CONTROL_IDS || end > self.detected.error_elements {
            return Err(Invalid::RequestIds {
                first: q.first_id(),
                slots: l.slots,
                max: self.detected.error_elements,
            }
            .into());
        }
        let (raid_id, aio_id, oq_id) = (self.next_iq, self.next_iq + 1, self.next_oq);
        let c = &self.detected.capability;
        if aio_id > c.max_inbound_queues || oq_id > c.max_outbound_queues {
            return Err(Invalid::QueueIds.into());
        }
        q.prepare();
        let a = q.bus_layout();
        let count = l.iq_elements as u16;
        let raid = self
            .admin(
                hal,
                &AdminRequest::CreateIq {
                    id: raid_id,
                    elements: a[0],
                    ci: a[1],
                    count,
                },
            )
            .await?;
        let raid_pi = self.index_reg(raid.index_offset)?;
        let aio = self
            .admin(
                hal,
                &AdminRequest::CreateIq {
                    id: aio_id,
                    elements: a[2],
                    ci: a[3],
                    count,
                },
            )
            .await?;
        let aio_pi = self.index_reg(aio.index_offset)?;
        self.admin(
            hal,
            &AdminRequest::ChangeIqProperty {
                id: aio_id,
                property: PQI_IQ_PROPERTY_IS_AIO_QUEUE,
            },
        )
        .await?;
        let oq = self
            .admin(
                hal,
                &AdminRequest::CreateOq {
                    id: oq_id,
                    elements: a[4],
                    pi: a[5],
                    count: l.oq_elements as u16,
                    element_bytes: OQ_ELEMENT_BYTES as u16,
                    int_msg_num: q.vector(),
                },
            )
            .await?;
        let oq_ci = self.index_reg(oq.index_offset)?;
        self.next_iq += 2;
        self.next_oq += 1;
        let c = Created {
            raid_iq: raid_id,
            aio_iq: aio_id,
            oq: oq_id,
            raid_pi: raid_pi.offset,
            aio_pi: aio_pi.offset,
            oq_ci: oq_ci.offset,
        };
        q.set_created(c);
        Ok(c)
    }

    /// Delete `q`'s queues (PQI `DELETE_IQ` ×2, `DELETE_OQ`). Its
    /// outstanding commands are the caller's to fail.
    pub async fn delete_queue_group<H: Hal + ?Sized, QM: Mmio, QD: DmaBuffer>(
        &mut self,
        hal: &H,
        q: &mut IoQueue<QM, QD>,
    ) -> Result<()> {
        let Some(c) = q.created() else {
            return Err(Invalid::NotCreated.into());
        };
        self.admin(hal, &AdminRequest::DeleteIq { id: c.raid_iq })
            .await?;
        self.admin(hal, &AdminRequest::DeleteIq { id: c.aio_iq })
            .await?;
        self.admin(hal, &AdminRequest::DeleteOq { id: c.oq })
            .await?;
        q.set_deleted();
        Ok(())
    }

    fn forget_queues(&mut self) {
        self.admin_iq.deleted();
        self.admin_oq.deleted();
        self.ctl_iq.deleted();
        self.ctl_oq.deleted();
        self.events.deleted();
        self.beat = None;
    }

    // ----------------------------------------------------------------------
    // The control channel
    // ----------------------------------------------------------------------

    fn post_control<B: Barrier + ?Sized, I: Iu>(&mut self, b: &B, iu: &I) -> Result<()> {
        match self.ctl_iq.post(&mut self.mem, iu) {
            Ok(_) => {
                self.ctl_iq.ring(b, &self.regs);
                Ok(())
            }
            Err(PostError::Full) => Err(Invalid::Busy.into()),
            Err(PostError::BadConsumer(ci)) => Err(Fault::ConsumerIndex {
                ci,
                elements: control::CONTROL_IQ_ELEMENTS,
            }
            .into()),
        }
    }

    fn control_ready(&self) -> Result<()> {
        if let State::Offline { reason } = self.state {
            return Err(Fault::Offline { reason }.into());
        }
        self.require(self.ctl_iq.pi_reg().is_some())
    }

    /// Post a RAID path request with its one data segment (if any) on the
    /// control queue. Never waits; the response comes back through
    /// [`poll_control`](Self::poll_control). Returns its request id.
    pub fn submit_raid<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        req: &RaidRequest,
        data: Option<Segment>,
    ) -> Result<u16> {
        self.control_ready()?;
        let Some(tag) = self.ctl_tags.reserve() else {
            return Err(Invalid::QueueFull.into());
        };
        let id = u16::from(tag);
        let segs = data.as_slice();
        let list = SgList::new(segs.len() as u32, 4);
        let iu = PathIu {
            head: req.head(id, CONTROL_OQ_ID, list),
            segs,
            list,
            chain: 0,
        };
        if let Err(e) = self.post_control(b, &iu) {
            self.ctl_tags.release(tag);
            return Err(e);
        }
        Ok(id)
    }

    /// Post a task management request on the control queue.
    pub fn submit_tmf<B: Barrier + ?Sized>(&mut self, b: &B, tmf: &TmfRequest) -> Result<u16> {
        self.control_ready()?;
        let Some(tag) = self.ctl_tags.reserve() else {
            return Err(Invalid::QueueFull.into());
        };
        let id = u16::from(tag);
        let iu = tmf.encode(id, CONTROL_OQ_ID);
        if let Err(e) = self.post_control(b, &iu) {
            self.ctl_tags.release(tag);
            return Err(e);
        }
        Ok(id)
    }

    /// A fixed IU on the control queue with a request id (event
    /// configuration, vendor general).
    fn submit_fixed<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        build: impl FnOnce(u16) -> FixedIu,
    ) -> Result<u16> {
        self.control_ready()?;
        let Some(tag) = self.ctl_tags.reserve() else {
            return Err(Invalid::QueueFull.into());
        };
        let id = u16::from(tag);
        if let Err(e) = self.post_control(b, &build(id)) {
            self.ctl_tags.release(tag);
            return Err(e);
        }
        Ok(id)
    }

    /// The next response on the control queue, if any; its request id is
    /// freed. Never waits.
    pub fn poll_control<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Response>> {
        let pi = match self.ctl_oq.producer(b, &self.mem) {
            Ok(pi) => pi,
            Err(pi) => {
                return Err(Fault::ProducerIndex {
                    pi,
                    elements: control::CONTROL_OQ_ELEMENTS,
                }
                .into());
            }
        };
        let Some(at) = self.ctl_oq.next(&self.mem, pi) else {
            return Ok(None);
        };
        let r = Response::parse(&Region {
            d: &self.mem,
            at,
            len: OQ_ELEMENT_BYTES,
        });
        self.ctl_oq.release(&self.regs);
        if r.request_id < CONTROL_IDS && self.ctl_tags.is_reserved(r.request_id as u8) {
            self.ctl_tags.release(r.request_id as u8);
        }
        Ok(Some(r))
    }

    /// Wait for the response to request `id` (`pqi_wait_for_completion_io()`
    /// with `pqi_check_ctrl_health()`): other responses are consumed and
    /// dropped (late answers to requests that timed out).
    async fn wait_response<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        what: Wait,
        bound: Bound,
        id: u16,
    ) -> Result<Response> {
        let check = self.cfg.timeouts.health_check;
        let mut last = hal.now();
        let r = wait::until(hal, what, bound, || {
            loop {
                match self.poll_control(hal) {
                    Err(e) => return Some(Err(e)),
                    Ok(Some(r)) if r.request_id == id => return Some(Ok(r)),
                    Ok(Some(_)) => {}
                    Ok(None) => break,
                }
            }
            let now = hal.now();
            if now - last >= check {
                last = now;
                if let Err(e) = self.check_running() {
                    return Some(Err(e));
                }
            }
            None
        })
        .await;
        match r {
            Ok(r) => r,
            Err(w) => {
                if self.sis_status().is_all_ones() {
                    Err(Error::Gone)
                } else {
                    Err(w.into())
                }
            }
        }
    }

    /// `pqi_submit_raid_request_synchronous()` for `req`, its data in
    /// `buf[..len]` (synced for the device before, for the CPU after).
    async fn raid_request<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        req: &RaidRequest,
        buf: &mut B,
        len: usize,
    ) -> Result<()> {
        need_len(buf, len)?;
        buf.sync_for_device(0, len);
        let seg = (len > 0).then(|| Segment::new(buf.bus_addr(), len as u32));
        let id = self.submit_raid(hal, req, seg)?;
        let r = self
            .wait_response(
                hal,
                Wait::Request {
                    iu: crate::wire::PQI_REQUEST_IU_RAID_PATH_IO,
                },
                self.cfg.timeouts.request,
                id,
            )
            .await?;
        buf.sync_for_cpu(0, len);
        Self::raid_result(errors, &r)
    }

    fn raid_result<E: DmaBuffer>(errors: &ErrorBuffer<E>, r: &Response) -> Result<()> {
        let iu = crate::wire::PQI_REQUEST_IU_RAID_PATH_IO;
        match r.iu_type {
            PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS | PQI_RESPONSE_IU_GENERAL_MANAGEMENT => Ok(()),
            PQI_RESPONSE_IU_RAID_PATH_IO_ERROR => {
                let Some(info) = errors.raid(r.word10) else {
                    return Err(Fault::Request {
                        iu,
                        data_out: 0,
                        status: 0,
                    }
                    .into());
                };
                match synchronous_ok(&info) {
                    Some(true) => Ok(()),
                    Some(false) => Err(Fault::Request {
                        iu,
                        data_out: info.data_out_result,
                        status: info.status,
                    }
                    .into()),
                    None => Err(Fault::Aborted { iu }.into()),
                }
            }
            t => Err(Fault::UnexpectedIu { iu: t }.into()),
        }
    }

    /// A control command (`pqi_send_ctrl_raid_request()`) to `lun`.
    async fn control_cmd<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        cmd: ControlCmd,
        lun: LunAddr,
        buf: &mut B,
        len: usize,
    ) -> Result<()> {
        let req = cmd.request(lun, len as u32);
        self.raid_request(hal, errors, &req, buf, len).await
    }

    /// `pqi_identify_controller()` / `pqi_get_ctrl_product_details()`:
    /// BMIC IDENTIFY CONTROLLER into `buf`.
    pub async fn identify_controller<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        buf: &mut B,
    ) -> Result<IdentifyController> {
        let cmd = ControlCmd::BmicRead {
            cmd: BMIC_IDENTIFY_CONTROLLER,
            index: 0,
        };
        self.control_cmd(
            hal,
            errors,
            cmd,
            LunAddr::CONTROLLER,
            buf,
            IDENTIFY_CONTROLLER_BYTES,
        )
        .await?;
        let id = IdentifyController::parse(&DmaBytes(&*buf));
        Ok(id)
    }

    /// `pqi_get_ctrl_serial_number()`: BMIC SENSE SUBSYSTEM INFORMATION's
    /// `ctrl_serial_number`.
    pub async fn serial_number<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        buf: &mut B,
    ) -> Result<[u8; 16]> {
        let cmd = ControlCmd::BmicRead {
            cmd: BMIC_SENSE_SUBSYSTEM_INFORMATION,
            index: 0,
        };
        self.control_cmd(
            hal,
            errors,
            cmd,
            LunAddr::CONTROLLER,
            buf,
            SENSE_SUBSYSTEM_BYTES,
        )
        .await?;
        let mut sn = [0u8; 16];
        buf.read_bytes(SUBSYSTEM_SERIAL_OFFSET, &mut sn);
        Ok(sn)
    }

    /// `pqi_set_diag_rescan()`: BMIC SENSE DIAG OPTIONS, set
    /// `PQI_FETCH_PTRAID_DATA`, BMIC SET DIAG OPTIONS (through `buf`).
    pub async fn set_diag_rescan<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        buf: &mut B,
    ) -> Result<()> {
        need_len(buf, 4)?;
        buf.zero(0, 4);
        let sense = ControlCmd::BmicRead {
            cmd: BMIC_SENSE_DIAG_OPTIONS,
            index: 0,
        };
        self.control_cmd(hal, errors, sense, LunAddr::CONTROLLER, buf, 4)
            .await?;
        let o = buf.read_u32_le(0) | PQI_FETCH_PTRAID_DATA;
        buf.write_u32_le(0, o);
        let set = ControlCmd::BmicWrite {
            cmd: BMIC_SET_DIAG_OPTIONS,
        };
        self.control_cmd(hal, errors, set, LunAddr::CONTROLLER, buf, 4)
            .await
    }

    /// `pqi_report_phys_logical_luns()`: CISS REPORT PHYSICAL (in the
    /// extended format the firmware features allow) or LOGICAL LUNS into
    /// `buf`, with an allocation length of the whole buffer. Returns the
    /// format to read it with ([`LunList`]); a list larger than the buffer
    /// shows as [`LunList::truncated`]. Linux appends the controller (an
    /// all-zero address) to the logical list; [`crate::wire::bmic::Device`]
    /// treats that address as the HBA.
    pub async fn report_luns<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        buf: &mut B,
        physical: bool,
    ) -> Result<ReportFormat> {
        need_len(buf, REPORT_LUN_HEADER_BYTES)?;
        let len = buf.len().min(u32::MAX as usize);
        buf.zero(0, REPORT_LUN_HEADER_BYTES);
        let ext4 = self
            .detected
            .features
            .contains(Features::RPL_EXTENDED_FORMAT_4_5);
        let cmd = if physical {
            ControlCmd::ReportPhysical {
                format: if ext4 {
                    CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_4
                } else {
                    CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2
                },
            }
        } else {
            ControlCmd::ReportLogical { flags: 0 }
        };
        self.control_cmd(hal, errors, cmd, LunAddr::CONTROLLER, buf, len)
            .await?;
        if !physical {
            return Ok(ReportFormat::Logical);
        }
        let flags = LunList::new(&DmaBytes(&*buf), ReportFormat::Physical8).flags();
        physical_format(flags, ext4).ok_or_else(|| {
            Unsupported::ReportFormat(
                flags & crate::wire::bmic::CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_MASK,
            )
            .into()
        })
    }

    /// `pqi_scsi_inquiry()`: INQUIRY (standard or VPD `page`) of `lun`
    /// into `buf[..len]`.
    pub async fn inquiry<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        lun: LunAddr,
        page: Option<u8>,
        buf: &mut B,
        len: usize,
    ) -> Result<()> {
        self.control_cmd(
            hal,
            errors,
            ControlCmd::Inquiry { vpd: page },
            lun,
            buf,
            len.min(255),
        )
        .await
    }

    /// `pqi_identify_physical_device()`: BMIC IDENTIFY PHYSICAL DEVICE of
    /// the drive at `addr` (its `CISS_GET_DRIVE_NUMBER()`), through `buf`.
    pub async fn identify_physical_device<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        addr: LunAddr,
        buf: &mut B,
    ) -> Result<IdentifyPhysical> {
        need_len(buf, IDENTIFY_PHYSICAL_BYTES)?;
        buf.zero(0, IDENTIFY_PHYSICAL_BYTES);
        let cmd = ControlCmd::BmicRead {
            cmd: BMIC_IDENTIFY_PHYSICAL_DEVICE,
            index: addr.drive_number(),
        };
        self.control_cmd(
            hal,
            errors,
            cmd,
            LunAddr::CONTROLLER,
            buf,
            IDENTIFY_PHYSICAL_BYTES,
        )
        .await?;
        Ok(IdentifyPhysical::parse(&DmaBytes(&*buf)))
    }

    /// `pqi_flush_cache()`: BMIC FLUSH CACHE with `event` through `buf`.
    pub async fn flush_cache<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        buf: &mut B,
        event: FlushEvent,
    ) -> Result<()> {
        need_len(buf, FLUSH_CACHE_BYTES)?;
        buf.zero(0, FLUSH_CACHE_BYTES);
        buf.write_u8(3, event as u8);
        self.control_cmd(
            hal,
            errors,
            ControlCmd::FlushCache,
            LunAddr::CONTROLLER,
            buf,
            FLUSH_CACHE_BYTES,
        )
        .await
    }

    /// `pqi_configure_events(true)`: REPORT VENDOR EVENT CONFIG into `buf`
    /// (1024 bytes), route every event Linux handles to the event queue,
    /// SET VENDOR EVENT CONFIG from `buf`. Returns the events routed.
    pub async fn enable_events<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        buf: &mut B,
    ) -> Result<u32> {
        need_len(buf, EVENT_CONFIG_BYTES)?;
        let seg = Segment::new(buf.bus_addr(), EVENT_CONFIG_BYTES as u32);
        buf.zero(0, EVENT_CONFIG_BYTES);
        buf.sync_for_device(0, EVENT_CONFIG_BYTES);
        let id = self.submit_fixed(hal, |id| {
            event_config_iu(
                PQI_REQUEST_IU_REPORT_VENDOR_EVENT_CONFIG,
                id,
                CONTROL_OQ_ID,
                seg,
            )
        })?;
        let t = self.cfg.timeouts.request;
        let r = self
            .wait_response(
                hal,
                Wait::Request {
                    iu: PQI_REQUEST_IU_REPORT_VENDOR_EVENT_CONFIG,
                },
                t,
                id,
            )
            .await?;
        Self::raid_result(errors, &r)?;
        buf.sync_for_cpu(0, EVENT_CONFIG_BYTES);
        let routed = {
            let mut cfg = [0u8; EVENT_CONFIG_BYTES];
            buf.read_bytes(0, &mut cfg);
            let routed = route_events(&mut cfg, EVENT_OQ_ID, true);
            buf.write_bytes(0, &cfg);
            routed
        };
        buf.sync_for_device(0, EVENT_CONFIG_BYTES);
        let id = self.submit_fixed(hal, |id| {
            event_config_iu(
                PQI_REQUEST_IU_SET_VENDOR_EVENT_CONFIG,
                id,
                CONTROL_OQ_ID,
                seg,
            )
        })?;
        let r = self
            .wait_response(
                hal,
                Wait::Request {
                    iu: PQI_REQUEST_IU_SET_VENDOR_EVENT_CONFIG,
                },
                t,
                id,
            )
            .await?;
        Self::raid_result(errors, &r)?;
        Ok(routed)
    }

    // ----------------------------------------------------------------------
    // The configuration table
    // ----------------------------------------------------------------------

    /// The configuration table in the BAR, as bytes.
    fn table(&self) -> Option<BarBytes<'_, M>> {
        let c = self.detected.caps;
        let base = c.config_table_offset as usize;
        let len = c.config_table_length as usize;
        (len != 0 && base.checked_add(len)? <= self.cfg.window).then_some(BarBytes {
            regs: &self.regs,
            base,
            len,
        })
    }

    /// `pqi_process_config_table()`: find the heartbeat counter, then
    /// negotiate firmware features (request what [`Config::features`]
    /// allows and the firmware supports, `host_max_known_feature`, a
    /// VENDOR GENERAL config table update, read back what is enabled).
    /// A failed update leaves every feature disabled, as in Linux.
    pub async fn process_config_table<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Features> {
        self.require(matches!(self.state, State::Configured | State::Running))?;
        let Some((table, base, len)) = self.table().map(|t| (ConfigTable::walk(&t), t.base, t.len))
        else {
            return Ok(Features::NONE);
        };
        // A table whose first section offset reads all ones: the device left.
        if self.regs.read32(base + 8) == u32::MAX {
            return Err(self.fail(hal, Error::Gone));
        }
        self.detected.table = table;
        let Some(sec) = table.features.filter(|x| x.fits(len as u32)) else {
            return Ok(Features::NONE);
        };
        let nbytes = sec.bytes();
        let mut sup = [0u8; FEATURE_BYTES];
        let mut held = [0u8; FEATURE_BYTES];
        for i in 0..nbytes {
            sup[i] = self.regs.read8(base + sec.supported(i) as usize);
            held[i] = self.regs.read8(base + sec.requested(i) as usize);
        }
        let supported = Features::from_bytes(sup);
        let want = requested(
            Features::from_bytes(held),
            Features(supported.0 & self.cfg.features.0),
        );
        if supported.0 & self.cfg.features.0 == 0 {
            return Ok(Features::NONE);
        }
        for i in 0..nbytes {
            self.regs
                .write8(base + sec.requested(i) as usize, want.byte(i));
        }
        if supported.contains(Features::MAX_KNOWN_FEATURE) {
            let at = base + sec.host_max_known() as usize;
            let [lo, hi] = PQI_FIRMWARE_FEATURE_MAXIMUM.to_le_bytes();
            self.regs.write8(at, lo);
            self.regs.write8(at + 1, hi);
        }
        let section = crate::wire::config_table::SECTION_FIRMWARE_FEATURES;
        let r = async {
            let id = self.submit_fixed(hal, |id| {
                config_table_update_iu(id, CONTROL_OQ_ID, section, section)
            })?;
            let r = self
                .wait_response(
                    hal,
                    Wait::Request {
                        iu: PQI_REQUEST_IU_VENDOR_GENERAL,
                    },
                    self.cfg.timeouts.request,
                    id,
                )
                .await?;
            match (r.iu_type, r.vendor_status()) {
                (PQI_RESPONSE_IU_VENDOR_GENERAL, 0) => Ok(()),
                (PQI_RESPONSE_IU_VENDOR_GENERAL, status) => {
                    Err(Fault::VendorGeneral { status }.into())
                }
                (other, _) => Err(Error::from(Fault::UnexpectedIu { iu: other })),
            }
        }
        .await;
        if let Err(e @ Error::Gone) = r {
            return Err(self.fail(hal, e));
        }
        if r.is_err() {
            log!(
                hal,
                Error,
                "failed to enable firmware features in PQI configuration table"
            );
            // linux: pqi_process_firmware_features() logs the failure and goes on with every feature disabled.
            hw::ignore(hal, Wait::FeatureUpdate, r);
            return Ok(Features::NONE);
        }
        let mut en = [0u8; FEATURE_BYTES];
        for (i, e) in en.iter_mut().enumerate().take(nbytes) {
            *e = self.regs.read8(base + sec.enabled(i) as usize);
        }
        let enabled = Features(Features::from_bytes(en).0 & want.0);
        self.detected.features = enabled;
        log!(hal, Info, "firmware features enabled: {:#x}", enabled.0);
        Ok(enabled)
    }

    // ----------------------------------------------------------------------
    // Start, heartbeat, events, interrupts
    // ----------------------------------------------------------------------

    /// The end of `pqi_ctrl_init()`'s bring-up: the interrupt mode, the
    /// heartbeat baseline (`pqi_start_heartbeat_timer()`), running.
    /// `activity` is the caller's count of interrupts that did work (or
    /// the sum of its queues' [`IoQueue::progress`]).
    pub async fn start<H: Hal + ?Sized>(&mut self, hal: &H, activity: u32) -> Result<Heartbeat> {
        self.require(self.state == State::Configured)?;
        if self.cfg.irq == IrqMode::Intx && !self.intx {
            // linux: pqi_change_irq_mode(IRQ_MODE_INTX) from none
            let m: u32 = self.regs.read(PQI_LEGACY_INTX_MASK_CLEAR);
            self.regs
                .write(PQI_LEGACY_INTX_MASK_CLEAR, m | PQI_LEGACY_INTX_MASK);
            if let Err(e) = self.sis_doorbell(hal, SIS_ENABLE_INTX).await {
                return Err(self.fail(hal, e));
            }
            self.intx = true;
        }
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(match self.heartbeat_counter() {
            Some(counter) if self.cfg.heartbeat => {
                self.beat = Some(Beat { activity, counter });
                Heartbeat::Alive {
                    next: hal.now() + self.cfg.timeouts.heartbeat,
                }
            }
            _ => Heartbeat::Off,
        })
    }

    /// Switch from INTx back to MSI-X (`pqi_change_irq_mode(IRQ_MODE_MSIX)`).
    pub async fn enable_msix<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.intx {
            self.regs
                .write(PQI_LEGACY_INTX_MASK_SET, PQI_LEGACY_INTX_MASK);
            self.intx = false;
            self.sis_doorbell(hal, SIS_ENABLE_MSIX).await?;
        }
        Ok(())
    }

    fn heartbeat_counter(&self) -> Option<u32> {
        let t = self.table()?;
        let off = self.detected.table.heartbeat?;
        Some(self.regs.read32(t.base + off as usize))
    }

    /// `pqi_heartbeat_timer_handler()`, due every [`Timeouts::heartbeat`]:
    /// the firmware has not panicked, and either `activity` or the
    /// heartbeat counter moved since the last look. A lockup takes the
    /// controller offline under [`Recovery::Linux`].
    pub fn heartbeat<H: Clock + Diag + ?Sized>(
        &mut self,
        hal: &H,
        activity: u32,
    ) -> Result<Heartbeat> {
        if self.state != State::Running {
            return Ok(Heartbeat::Off);
        }
        let s = self.sis_status();
        if s.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        let lockup = if s.is_set(SisStatus::KERNEL_PANIC) {
            Some(ShutdownReason::FirmwareKernelNotUp)
        } else if let (Some(prev), Some(counter)) = (self.beat, self.heartbeat_counter()) {
            if counter == u32::MAX && self.sis_status().is_all_ones() {
                return Err(self.fail(hal, Error::Gone));
            }
            let now = Beat { activity, counter };
            self.beat = Some(now);
            (!heartbeat_alive(prev, now)).then_some(ShutdownReason::NoHeartbeat)
        } else {
            return Ok(Heartbeat::Off);
        };
        if let Some(reason) = lockup {
            log!(hal, Error, "{reason}");
            if self.cfg.recovery == Recovery::Linux {
                self.take_offline(hal, reason)?;
            }
            return Ok(Heartbeat::Lockup(reason));
        }
        Ok(Heartbeat::Alive {
            next: hal.now() + self.cfg.timeouts.heartbeat,
        })
    }

    /// `pqi_take_ctrl_offline()`: write the reason (with firmware triage)
    /// and trigger the firmware's shutdown (`sis_shutdown_ctrl()`, unless
    /// [`Config::ctrl_shutdown`] is off or the firmware panicked). The
    /// caller fails everything outstanding ([`IoQueue::abandon`]). `Gone`
    /// (the state is offline all the same) if the status read all ones.
    pub fn take_offline<H: Diag + ?Sized>(
        &mut self,
        hal: &H,
        reason: ShutdownReason,
    ) -> Result<()> {
        if matches!(self.state, State::Offline { .. }) {
            return Ok(());
        }
        let mut gone = false;
        if self.cfg.ctrl_shutdown {
            let s = self.sis_status();
            gone = s.is_all_ones();
            if !s.is_all_ones() && !s.is_set(SisStatus::KERNEL_PANIC) {
                if self.detected.features.contains(Features::FW_TRIAGE) {
                    self.regs
                        .write(SIS_CTRL_SHUTDOWN_REASON_CODE, reason.code());
                }
                self.regs
                    .write(SIS_HOST_TO_CTRL_DOORBELL, SIS_TRIGGER_SHUTDOWN);
            }
        }
        log!(
            hal,
            Error,
            "controller offline: reason code {:#x} ({reason})",
            reason.code()
        );
        lifecycle::enter(hal, &mut self.state, State::Offline { reason });
        if gone { Err(Error::Gone) } else { Ok(()) }
    }

    /// `pqi_process_event_intr()`: read the event queue, keep the latest
    /// event of each supported type that asks for acknowledgement, store
    /// the consumer index. Never waits. A producer index out of range is
    /// [`Escalation::Offline`]'s `EventPiOutOfRange`.
    pub fn poll_events<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<EventSummary> {
        let mut sum = EventSummary::default();
        if self.events.ci_reg().is_none() {
            return Ok(sum);
        }
        let pi = match self.events.producer(b, &self.mem) {
            Ok(pi) => pi,
            Err(pi) => {
                return Err(Fault::ProducerIndex {
                    pi,
                    elements: EVENT_QUEUE_ELEMENTS,
                }
                .into());
            }
        };
        while let Some(at) = self.events.next(&self.mem, pi) {
            sum.events += 1;
            let e = EventResponse::parse(&Region {
                d: &self.mem,
                at,
                len: EVENT_ELEMENT_BYTES,
            });
            if let Some(i) = event_index(e.event_type)
                && e.ack
            {
                self.pending[i] = Some(e);
            }
        }
        if sum.events > 0 {
            self.events.release(&self.regs);
        }
        for e in self.pending.iter().flatten() {
            sum.pending += 1;
            match e.event_type {
                PQI_EVENT_TYPE_OFA => sum.ofa = true,
                t => {
                    sum.rescan = true;
                    sum.logical |= t == PQI_EVENT_TYPE_LOGICAL_DEVICE;
                    sum.aio_state |= t == PQI_EVENT_TYPE_AIO_STATE_CHANGE;
                }
            }
        }
        Ok(sum)
    }

    /// `pqi_event_worker()`'s acknowledgements: one ACKNOWLEDGE VENDOR
    /// EVENT IU per pending event (OFA events excepted: not supported).
    /// Returns the events acknowledged.
    pub async fn acknowledge_events<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<u32> {
        self.control_ready()?;
        let mut n = 0;
        for i in 0..self.pending.len() {
            let Some(e) = self.pending[i] else { continue };
            if e.event_type == PQI_EVENT_TYPE_OFA {
                continue;
            }
            let iu = e.ack_iu(CONTROL_OQ_ID);
            // linux: pqi_send_event_ack() spins until the IQ has room.
            let mut posted = false;
            let r = wait::until(
                hal,
                Wait::Request {
                    iu: crate::wire::PQI_REQUEST_IU_ACKNOWLEDGE_VENDOR_EVENT,
                },
                self.cfg.timeouts.request,
                || match self.post_control(hal, &iu) {
                    Ok(()) => {
                        posted = true;
                        Some(Ok(()))
                    }
                    Err(Error::Invalid(Invalid::Busy)) => None,
                    Err(e) => Some(Err(e)),
                },
            )
            .await;
            r??;
            debug_assert!(posted);
            self.pending[i] = None;
            n += 1;
        }
        Ok(n)
    }

    /// Apply an interrupt of vector 0 (the event queue shares it with the
    /// first queue group): [`poll_events`](Self::poll_events).
    pub fn on_irq<B: Barrier + ?Sized>(&mut self, b: &B, irq: Irq) -> Result<EventSummary> {
        if irq.gone {
            return Err(Error::Gone);
        }
        if !irq.valid {
            return Ok(EventSummary::default());
        }
        self.poll_events(b)
    }

    // ----------------------------------------------------------------------
    // Recovery
    // ----------------------------------------------------------------------

    /// One `pqi_lun_reset()`: a LUN RESET TMF for `n` and its result.
    async fn lun_reset_once<H: Hal + ?Sized>(&mut self, hal: &H, n: Nexus) -> Result<TmfResult> {
        let tmf = TmfRequest {
            lun: n.addr,
            ml_lun: if n.physical
                && self
                    .detected
                    .features
                    .contains(Features::MULTI_LUN_DEVICE_SUPPORT)
            {
                n.lun
            } else {
                0
            },
            timeout: if self.detected.features.contains(Features::TMF_IU_TIMEOUT) {
                self.cfg.timeouts.lun_reset_firmware.as_secs() as u16
            } else {
                0
            },
            function: SOP_TASK_MANAGEMENT_LUN_RESET,
        };
        let id = self.submit_tmf(hal, &tmf)?;
        let r = self
            .wait_response(hal, Wait::LunReset, self.cfg.timeouts.lun_reset, id)
            .await?;
        if r.iu_type != PQI_RESPONSE_IU_TASK_MANAGEMENT {
            return Err(Fault::UnexpectedIu { iu: r.iu_type }.into());
        }
        Ok(r.tmf().result())
    }

    /// `pqi_device_reset()`: wait for `q`'s inbound queues to drain, reset
    /// the LUN (`pqi_lun_reset_with_retries()`: up to [`Retries::lun_reset`]
    /// more attempts [`Timeouts::lun_reset_retry`] apart), then reap `q`
    /// until none of the LUN's commands is outstanding (completions go to
    /// `done`). [`Escalation::Done`] or [`Escalation::DeviceFailed`];
    /// `Gone` if the device left. With [`Recovery::Manual`], one TMF and
    /// no wait for the LUN's commands.
    pub async fn reset_lun<H: Hal + ?Sized, QM: Mmio, QD: DmaBuffer, E: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        q: &mut IoQueue<QM, QD>,
        n: Nexus,
        mut done: impl FnMut(Completion),
    ) -> Result<Escalation> {
        if matches!(self.state, State::Offline { .. }) {
            return Ok(Escalation::DeviceFailed);
        }
        log!(
            hal,
            Error,
            "resetting LUN {} of {:#018x}",
            n.lun,
            n.addr.as_u64()
        );
        self.check_running()?;
        let t = self.cfg.timeouts;
        let check = t.health_check;
        let mut last = hal.now();
        let drained = wait::until(hal, Wait::InboundDrain, t.inbound_drain, || {
            if q.inbound_drained() {
                return Some(Ok(()));
            }
            let now = hal.now();
            if now - last >= check {
                last = now;
                if let Err(e) = self.check_running() {
                    return Some(Err(e));
                }
            }
            None
        })
        .await;
        match drained {
            Ok(Ok(())) => {}
            Ok(Err(e)) => return Err(e),
            Err(_) => return Ok(Escalation::DeviceFailed),
        }
        let mut tries = 0u8;
        let ok = loop {
            match self.lun_reset_once(hal, n).await {
                Ok(TmfResult::Done) => break true,
                Ok(TmfResult::NoLun) => break false,
                Err(Error::Gone) => return Err(Error::Gone),
                Err(Error::Device(Fault::KernelPanic { .. } | Fault::Offline { .. })) => {
                    break false;
                }
                Ok(TmfResult::Rejected | TmfResult::Failed(_)) | Err(_) => {
                    tries += 1;
                    if tries > self.cfg.retries.lun_reset || self.cfg.recovery == Recovery::Manual {
                        break false;
                    }
                    hal.sleep(t.lun_reset_retry).await;
                }
            }
        };
        if self.cfg.recovery == Recovery::Manual {
            return Ok(if ok {
                Escalation::Done
            } else {
                Escalation::DeviceFailed
            });
        }
        let bound = if ok {
            t.pending_io
        } else {
            t.pending_io.with_limit(t.pending_io_failed)
        };
        let pending = wait::until(hal, Wait::PendingIo, bound, || {
            for c in q.completions(hal, errors) {
                done(c);
            }
            (q.outstanding_for(n) == 0).then_some(())
        })
        .await;
        let escalation = if ok && pending.is_ok() {
            Escalation::Done
        } else {
            Escalation::DeviceFailed
        };
        log!(hal, Error, "reset of LUN {}: {escalation}", n.lun);
        if self.sis_status().is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(escalation)
    }

    /// `pqi_eh_abort_handler()`: Linux aborts a command by resetting its
    /// LUN. A command no longer outstanding is done already.
    pub async fn abort<H: Hal + ?Sized, QM: Mmio, QD: DmaBuffer, E: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        q: &mut IoQueue<QM, QD>,
        tag: u8,
        done: impl FnMut(Completion),
    ) -> Result<Escalation> {
        match q.nexus(tag) {
            None => Ok(Escalation::Done),
            Some(n) => self.reset_lun(hal, errors, q, n, done).await,
        }
    }

    /// `pqi_shutdown()`: flush the controller cache for `event` (a failure
    /// is only reported, as Linux logs it), then reset the PQI device.
    pub async fn shutdown<H: Hal + ?Sized, E: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        errors: &ErrorBuffer<E>,
        buf: &mut B,
        event: FlushEvent,
    ) -> Result<()> {
        let r = self.flush_cache(hal, errors, buf, event).await;
        if let Err(Error::Gone) = r {
            return Err(self.fail(hal, Error::Gone));
        }
        if r.is_err() {
            log!(
                hal,
                Error,
                "unable to flush controller cache during shutdown"
            );
        }
        // linux: pqi_shutdown(): "unable to flush controller cache during shutdown", then the reset.
        hw::ignore(hal, Wait::ShutdownFlush, r);
        // linux: pqi_shutdown() ignores pqi_reset()'s result.
        hw::ignore(hal, Wait::PqiReset, self.pqi_reset(hal).await);
        self.forget_queues();
        lifecycle::enter(hal, &mut self.state, State::Stopped);
        Ok(())
    }
}

/// A window of the BAR as a [`hw::ByteSource`] (the configuration table,
/// read in place).
struct BarBytes<'a, M> {
    regs: &'a M,
    base: usize,
    len: usize,
}

impl<M: Mmio> hw::ByteSource for BarBytes<'_, M> {
    fn len(&self) -> usize {
        self.len
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        for (i, d) in dst.iter_mut().enumerate() {
            *d = self.regs.read8(self.base + offset + i);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::PQI;
    use hw::PciId;

    #[test]
    fn for_pci_binds_the_table() {
        let k = PciKey::new(PQI).with_subsystem(PciId::new(0x9005, 0x0800));
        let c = Config::for_pci(k, 0x8000).unwrap();
        assert!(!c.board.wildcard);
        assert_eq!(c.timeouts, Timeouts::LINUX);
        assert!(!c.features.contains(Features::OFA));
        assert!(c.features.contains(Features::RPL_EXTENDED_FORMAT_4_5));
        assert!(Config::for_pci(PciKey::new(PciId::new(0x9005, 0x0001)), 0x8000).is_none());
    }

    #[test]
    fn heartbeat_rule() {
        let b = |activity, counter| Beat { activity, counter };
        assert!(heartbeat_alive(b(1, 1), b(2, 1)));
        assert!(heartbeat_alive(b(1, 1), b(1, 2)));
        assert!(!heartbeat_alive(b(1, 1), b(1, 1)));
        assert_eq!(reset_bound(30, ms(100)).limit, s(3));
    }
}
