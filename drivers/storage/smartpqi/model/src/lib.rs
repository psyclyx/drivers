//! # halos-smartpqi-model
//!
//! A software SmartPQI controller implementing [`sim::Device`], written
//! from the firmware's side of the protocol in Linux `smartpqi.h`,
//! `smartpqi_sis.c` and the PQI register layout, for exercising
//! `halos-smartpqi`:
//!
//! * SIS mode: the firmware status (`KERNEL_UP` after a configurable
//!   boot, `KERNEL_PANIC` on injection), the mailboxes and the command
//!   doorbell (GET_ADAPTER_PROPERTIES, GET_PQI_CAPABILITIES,
//!   INIT_BASE_STRUCT_ADDRESS), host-to-controller doorbell bits that
//!   clear after a while (REENABLE_SIS_MODE, ENABLE_MSIX/INTX,
//!   PQI_RESET_QUIESCE, SOFT_RESET, TRIGGER_SHUTDOWN), the driver scratch
//!   register, the product id; optionally left in PQI mode by a previous
//!   driver;
//! * PQI mode: the signature, `function_and_status_code`,
//!   `device_status`, the admin queue pair (CREATE ADMIN QUEUE PAIR), the
//!   hard reset through `device_reset`, legacy INTx registers;
//! * admin IUs: REPORT DEVICE CAPABILITY, CREATE/DELETE IQ/OQ, CHANGE IQ
//!   PROPERTY, with producer/consumer index registers it places in the BAR;
//! * operational queues: IUs fetched across element boundaries, RAID path
//!   requests to the controller (CISS REPORT LOGICAL/PHYSICAL LUNS in
//!   extended formats 2 and 4, BMIC IDENTIFY CONTROLLER / PHYSICAL
//!   DEVICE, SENSE SUBSYSTEM INFORMATION, SENSE/SET DIAG OPTIONS, FLUSH
//!   CACHE, INQUIRY), to logical volumes and to physical drives, AIO path
//!   requests by handle, chained SG lists, LUN reset TMFs, REPORT/SET
//!   VENDOR EVENT CONFIG, event acknowledgements, VENDOR GENERAL
//!   configuration table updates; completions after a configurable
//!   latency, with RAID and AIO error elements in the host's error buffer
//!   (CHECK CONDITION with sense, underflow, aborted);
//! * the PQI configuration table in the BAR (general info, firmware
//!   features with supported/requested/enabled bitmaps, a heartbeat
//!   counter that advances once a second, soft reset);
//! * the event queue: injected events posted where SET VENDOR EVENT
//!   CONFIG routed them;
//! * the volumes and drives as [`scsi_model::ScsiModel`] targets;
//! * faults ([`Inject`]): firmware panic, heartbeat stall, hung commands,
//!   AIO path disabled, a TMF response code, an admin or SIS status, a
//!   producer index out of range, a failed feature update;
//!   [`vanish`](PqiModel::vanish).

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(
    clippy::std_instead_of_core,
    clippy::alloc_instead_of_core,
    clippy::many_single_char_names
)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::{BusAddr, Instant};
use scsi::{Inquiry, PeripheralType, SenseKey, Status};
use scsi_model::ScsiModel;
use sim::regfile::DwordRegs;
use sim::{Bus, Ctx, Device, Presence, Width};
use smartpqi::regs::{
    self, PQI_CREATE_ADMIN_QUEUE_PAIR, PQI_DEVICE_REGISTERS_OFFSET, PQI_DEVICE_SIGNATURE,
    PQI_DEVICE_STATE_ADMIN_QUEUE_PAIR_READY, PQI_DEVICE_STATE_ALL_REGISTERS_READY,
    PQI_DRIVER_SCRATCH_PQI_MODE, PQI_LEGACY_INTX_MASK, PQI_LEGACY_INTX_PENDING,
    PQI_RESET_ACTION_COMPLETED, PQI_RESET_ACTION_RESET, PQI_STATUS_IDLE, SIS_CMD_COMPLETE,
    SIS_CMD_GET_ADAPTER_PROPERTIES, SIS_CMD_GET_PQI_CAPABILITIES, SIS_CMD_INIT_BASE_STRUCT_ADDRESS,
    SIS_CMD_READY, SIS_CMD_STATUS_SUCCESS, SIS_ENABLE_INTX, SIS_ENABLE_MSIX,
    SIS_EXTENDED_PROPERTIES_SUPPORTED, SIS_PQI_MODE_SUPPORTED, SIS_PQI_RESET_QUIESCE,
    SIS_PQI_RESET_QUIESCE_SUPPORTED, SIS_REENABLE_SIS_MODE, SIS_SMARTARRAY_FEATURES_SUPPORTED,
    SIS_SOFT_RESET, SIS_TRIGGER_SHUTDOWN, SisStatus,
};
use smartpqi::wire::admin::{
    AdminRequest, AdminResponse, DeviceCapability, PQI_GENERAL_ADMIN_IU_LENGTH,
};
use smartpqi::wire::bmic::{
    BMIC_FLUSH_CACHE, BMIC_IDENTIFY_CONTROLLER, BMIC_IDENTIFY_PHYSICAL_DEVICE, BMIC_READ,
    BMIC_SENSE_DIAG_OPTIONS, BMIC_SENSE_SUBSYSTEM_INFORMATION, BMIC_SET_DIAG_OPTIONS, BMIC_WRITE,
    CISS_REPORT_LOG, CISS_REPORT_PHYS, CISS_REPORT_PHYS_DEV_FLAG_AIO_ENABLED,
    CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2, CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_4,
    IDENTIFY_PHYSICAL_BYTES, IdentifyController, IdentifyPhysical, LunAddr, SA_DEVICE_TYPE_SAS,
    SUBSYSTEM_SERIAL_OFFSET,
};
use smartpqi::wire::config_table::{
    Features, PQI_CONFIG_TABLE_SIGNATURE, SECTION_FIRMWARE_FEATURES, SECTION_GENERAL_INFO,
    SECTION_HEARTBEAT, SECTION_SOFT_RESET,
};
use smartpqi::wire::error_info::{
    AioErrorInfo, RaidErrorInfo, aio_service, aio_status, data_result,
};
use smartpqi::wire::iu::{
    AioRequest, CISS_SG_CHAIN, Direction, EventResponse, RaidRequest, Response, SG_BYTES,
    SG_OFFSET, SOP_TMF_FUNCTION_SUCCEEDED, SgDescriptor, TmfRequest,
};
use smartpqi::wire::sis::BaseStruct;
use smartpqi::wire::{
    ERROR_ELEMENT_BYTES, IuHeader, PQI_REQUEST_HEADER_LENGTH,
    PQI_REQUEST_IU_ACKNOWLEDGE_VENDOR_EVENT, PQI_REQUEST_IU_AIO_PATH_IO,
    PQI_REQUEST_IU_GENERAL_ADMIN, PQI_REQUEST_IU_RAID_PATH_IO,
    PQI_REQUEST_IU_REPORT_VENDOR_EVENT_CONFIG, PQI_REQUEST_IU_SET_VENDOR_EVENT_CONFIG,
    PQI_REQUEST_IU_TASK_MANAGEMENT, PQI_REQUEST_IU_VENDOR_GENERAL,
    PQI_RESPONSE_IU_AIO_PATH_DISABLED, PQI_RESPONSE_IU_AIO_PATH_IO_ERROR,
    PQI_RESPONSE_IU_AIO_PATH_IO_SUCCESS, PQI_RESPONSE_IU_GENERAL_ADMIN,
    PQI_RESPONSE_IU_GENERAL_MANAGEMENT, PQI_RESPONSE_IU_RAID_PATH_IO_ERROR,
    PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS, PQI_RESPONSE_IU_TASK_MANAGEMENT,
    PQI_RESPONSE_IU_VENDOR_GENERAL,
};

/// The BAR the model decodes.
pub const BAR_LEN: usize = 0x8000;
/// Where the model puts its queue index registers (from the PQI registers).
pub const INDEX_REGS: usize = 0x100;
/// Where the configuration table is in the BAR.
pub const CONFIG_TABLE: usize = 0x6000;
/// Its length.
pub const CONFIG_TABLE_LEN: usize = 0x80;
/// Index registers the model has.
pub const MAX_INDEX_REGS: usize = 256;
/// A physical drive's AIO handle is this plus its index.
pub const AIO_HANDLE_BASE: u32 = 0x1000;

/// The CISS address of logical volume `v`.
#[must_use]
pub const fn volume_addr(v: u8) -> LunAddr {
    LunAddr([v, 0, 0, 0x40, 0, 0, 0, 0])
}

/// The CISS address of physical drive `d` (bus 1, target `d`).
#[must_use]
pub const fn drive_addr(d: u8) -> LunAddr {
    LunAddr([0, 0, 0, 0, 0, 0, d, 0x01])
}

/// The controller's properties and timing.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// From power-on (or a soft reset) to `SIS_CTRL_KERNEL_UP`.
    pub boot: Duration,
    /// A SIS mailbox command's latency.
    pub sis_latency: Duration,
    /// How long a host-to-controller doorbell bit stays set.
    pub doorbell_latency: Duration,
    /// From INIT_BASE_STRUCT_ADDRESS to the PQI registers being ready.
    pub pqi_mode_latency: Duration,
    /// An admin request's latency (and the admin queue pair's creation).
    pub admin_latency: Duration,
    /// A command's latency.
    pub io_latency: Duration,
    /// A PQI hard reset's duration.
    pub reset_latency: Duration,
    /// Mailbox 1 of GET_ADAPTER_PROPERTIES.
    pub properties: u32,
    /// Mailbox 4 of GET_ADAPTER_PROPERTIES.
    pub extended_properties: u32,
    /// `max_sg_entries`.
    pub max_sg_entries: u32,
    /// `max_transfer_size`.
    pub max_transfer_size: u32,
    /// `max_outstanding_requests`.
    pub max_outstanding: u32,
    /// `sis_product_identifier`.
    pub product_id: u32,
    /// The PQI device capability.
    pub capability: DeviceCapability,
    /// `max_reset_timeout` (100 ms units).
    pub max_reset_timeout: u16,
    /// Firmware features supported.
    pub features: Features,
    /// The configuration table has a heartbeat section.
    pub heartbeat: bool,
    /// Logical volumes, addresses [`volume_addr`]`(0..)`.
    pub volumes: u8,
    /// Physical drives, addresses [`drive_addr`]`(0..)`.
    pub drives: u8,
    /// Physical drives report AIO enabled with handles.
    pub aio: bool,
    /// The SCSI target each volume and drive is.
    pub disk: scsi_model::ModelConfig,
    /// A previous driver left the controller in PQI mode with the kernel
    /// not up (`pqi_force_sis_mode()` must revert it).
    pub left_in_pqi: bool,
    /// The controller's serial number.
    pub serial: [u8; 16],
}

impl Default for ModelConfig {
    /// A SmartRAID with one volume and two AIO drives, booted in 50 ms,
    /// PQI capable with reset quiesce, 1152-byte IUs, every feature but
    /// the three the driver does not implement.
    fn default() -> Self {
        let disk = scsi_model::ModelConfig {
            power_on_unit_attention: false,
            ..scsi_model::ModelConfig::default()
        };
        Self {
            boot: Duration::from_millis(50),
            sis_latency: Duration::from_millis(2),
            doorbell_latency: Duration::from_millis(3),
            pqi_mode_latency: Duration::from_millis(5),
            admin_latency: Duration::from_micros(200),
            io_latency: Duration::from_micros(50),
            reset_latency: Duration::from_millis(300),
            properties: SIS_EXTENDED_PROPERTIES_SUPPORTED,
            extended_properties: SIS_SMARTARRAY_FEATURES_SUPPORTED
                | SIS_PQI_MODE_SUPPORTED
                | SIS_PQI_RESET_QUIESCE_SUPPORTED,
            max_sg_entries: 128,
            max_transfer_size: 1 << 20,
            max_outstanding: 512,
            product_id: 0x0107,
            capability: DeviceCapability {
                max_inbound_queues: 32,
                max_elements_per_iq: 64,
                max_iq_element_length: 128,
                max_outbound_queues: 32,
                max_elements_per_oq: 128,
                max_oq_element_length: 32,
                max_inbound_iu_length: 1152,
                inbound_spanning: true,
                outbound_spanning: false,
            },
            max_reset_timeout: 30,
            features: Features(Features::LINUX.0 | Features::UNIQUE_SATA_WWN.0),
            heartbeat: true,
            volumes: 1,
            drives: 2,
            aio: true,
            disk,
            left_in_pqi: false,
            serial: *b"PURE-PQI-0000001",
        }
    }
}

/// A fault the test makes happen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inject {
    /// `SIS_CTRL_KERNEL_PANIC` with mailbox 7 = `code`.
    Panic {
        /// The status code.
        code: u32,
    },
    /// The heartbeat counter stops.
    HeartbeatStall,
    /// Commands are fetched but not completed until a LUN reset aborts them.
    Hang,
    /// Commands complete again.
    Unhang,
    /// The next AIO command answers `PQI_RESPONSE_IU_AIO_PATH_DISABLED`.
    AioPathDisabled,
    /// The next TMF answers with this response code.
    Tmf(u8),
    /// The next admin request with `function` answers `status`.
    AdminStatus {
        /// The function.
        function: u8,
        /// The status.
        status: u8,
    },
    /// The next SIS command `cmd` completes with `status`.
    SisStatus {
        /// The command.
        cmd: u32,
        /// The status.
        status: u32,
    },
    /// Write `pi` into the producer index of outbound queue `oq`.
    ProducerIndex {
        /// The queue id.
        oq: u16,
        /// The bogus index.
        pi: u32,
    },
    /// The next VENDOR GENERAL request fails with this status.
    VendorStatus(u16),
    /// Post an event of `event_type` to the queue it is routed to.
    Event {
        /// `PQI_EVENT_TYPE_*`.
        event_type: u8,
        /// `event_id`.
        event_id: u16,
    },
}

/// One IU the firmware executed, for tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Executed {
    /// `iu_type`.
    pub iu: u8,
    /// The inbound queue it came on.
    pub iq: u16,
    /// `request_id` (0 where the IU has none).
    pub request_id: u16,
    /// The CDB's first byte (RAID/AIO), the TMF function, else 0.
    pub op: u8,
    /// The descriptors the IU carried (chain descriptor included).
    pub descriptors: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum IndexReg {
    AdminIqPi,
    AdminOqCi,
    IqPi(u16),
    OqCi(u16),
}

#[derive(Debug, Clone, Copy)]
struct Iq {
    id: u16,
    elements: u64,
    ci_addr: u64,
    count: u32,
    element_bytes: usize,
    ci: u32,
    aio: bool,
}

#[derive(Debug, Clone, Copy)]
struct Oq {
    id: u16,
    elements: u64,
    pi_addr: u64,
    count: u32,
    element_bytes: usize,
    pi: u32,
    ci: u32,
    vector: u16,
}

#[derive(Debug, Clone)]
struct Pending {
    at: Instant,
    oq: u16,
    response: Vec<u8>,
    hold: bool,
    target: Option<LunAddr>,
    request_id: u16,
    /// Data-in and where it goes.
    data_in: Option<(Vec<SgDescriptor>, Vec<u8>)>,
    /// An error element to write first.
    error: Option<(u16, Vec<u8>)>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    Sis,
    Pqi,
}

/// The model. See the [crate docs](crate).
pub struct PqiModel {
    cfg: ModelConfig,
    presence: Presence,
    now: Instant,
    mode: Mode,
    kernel_up_at: Option<Instant>,
    panic: Option<u32>,
    mailbox: [u32; 8],
    sis_done_at: Option<(Instant, u32)>,
    ctrl_to_host: u32,
    host_to_ctrl: u32,
    doorbell_clear_at: Option<Instant>,
    scratch: u32,
    intr_mask: u32,
    shutdown_reason: u32,
    shutdown: bool,
    pqi_ready_at: Option<Instant>,
    pqi_ready: bool,
    function_status: u8,
    admin_ready_at: Option<Instant>,
    admin_addrs: [u64; 4],
    admin_params: u32,
    reset_reg: u32,
    reset_done_at: Option<Instant>,
    intx_masked: bool,
    intx: bool,
    msix: bool,
    error_buffer: Option<(u64, u32)>,
    index_regs: Vec<IndexReg>,
    iqs: Vec<Iq>,
    oqs: Vec<Oq>,
    pending: VecDeque<Pending>,
    table: Vec<u8>,
    heartbeat_stalled: Option<u32>,
    event_routes: Vec<(u8, u16)>,
    acked: Vec<(u8, u16)>,
    executed: Vec<Executed>,
    hang: bool,
    aio_disabled_next: bool,
    tmf_code: Option<u8>,
    admin_status: Option<(u8, u8)>,
    sis_status: Option<(u32, u32)>,
    vendor_status: Option<u16>,
    flushes: Vec<u8>,
    diag_options: u32,
    soft_resets: u32,
    pqi_resets: u32,
    volumes: Vec<ScsiModel>,
    drives: Vec<ScsiModel>,
}

const ADMIN: u16 = 0;
const FEATURES_AT: usize = 12 + 20;
const FEATURE_N: usize = 3;
const HEARTBEAT_AT: usize = FEATURES_AT + 4 + 16;
const SOFT_RESET_AT: usize = HEARTBEAT_AT + 8;

impl PqiModel {
    /// A controller as `cfg` describes, powered on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let volumes = (0..cfg.volumes).map(|_| ScsiModel::new(cfg.disk)).collect();
        let drives = (0..cfg.drives).map(|_| ScsiModel::new(cfg.disk)).collect();
        let mut m = Self {
            presence: Presence::new(BAR_LEN),
            now: Instant::ZERO,
            mode: if cfg.left_in_pqi {
                Mode::Pqi
            } else {
                Mode::Sis
            },
            kernel_up_at: if cfg.left_in_pqi {
                None
            } else {
                Some(Instant::ZERO + cfg.boot)
            },
            panic: None,
            mailbox: [0; 8],
            sis_done_at: None,
            ctrl_to_host: 0,
            host_to_ctrl: 0,
            doorbell_clear_at: None,
            scratch: if cfg.left_in_pqi {
                PQI_DRIVER_SCRATCH_PQI_MODE
            } else {
                0
            },
            intr_mask: 0,
            shutdown_reason: 0,
            shutdown: false,
            pqi_ready_at: None,
            pqi_ready: cfg.left_in_pqi,
            function_status: PQI_STATUS_IDLE,
            admin_ready_at: None,
            admin_addrs: [0; 4],
            admin_params: 0,
            reset_reg: 0,
            reset_done_at: None,
            intx_masked: true,
            intx: false,
            msix: true,
            error_buffer: None,
            index_regs: Vec::new(),
            iqs: Vec::new(),
            oqs: Vec::new(),
            pending: VecDeque::new(),
            table: Vec::new(),
            heartbeat_stalled: None,
            event_routes: Vec::new(),
            acked: Vec::new(),
            executed: Vec::new(),
            hang: false,
            aio_disabled_next: false,
            tmf_code: None,
            admin_status: None,
            sis_status: None,
            vendor_status: None,
            flushes: Vec::new(),
            diag_options: 0,
            soft_resets: 0,
            pqi_resets: 0,
            volumes,
            drives,
            cfg,
        };
        m.table = m.build_table();
        m
    }

    fn build_table(&self) -> Vec<u8> {
        let mut t = vec![0u8; CONFIG_TABLE_LEN];
        t[..8].copy_from_slice(&PQI_CONFIG_TABLE_SIGNATURE);
        t[8..12].copy_from_slice(&12u32.to_le_bytes());
        // General info.
        let g = 12;
        t[g..g + 2].copy_from_slice(&SECTION_GENERAL_INFO.to_le_bytes());
        t[g + 2..g + 4].copy_from_slice(&(FEATURES_AT as u16).to_le_bytes());
        t[g + 4..g + 8].copy_from_slice(&20u32.to_le_bytes());
        t[g + 8..g + 12].copy_from_slice(&self.cfg.max_outstanding.to_le_bytes());
        t[g + 12..g + 16].copy_from_slice(&self.cfg.max_transfer_size.to_le_bytes());
        t[g + 16..g + 20].copy_from_slice(&self.cfg.max_sg_entries.to_le_bytes());
        // Firmware features.
        let f = FEATURES_AT;
        let next = if self.cfg.heartbeat {
            HEARTBEAT_AT
        } else {
            SOFT_RESET_AT
        };
        t[f..f + 2].copy_from_slice(&SECTION_FIRMWARE_FEATURES.to_le_bytes());
        t[f + 2..f + 4].copy_from_slice(&(next as u16).to_le_bytes());
        t[f + 4..f + 6].copy_from_slice(&(FEATURE_N as u16).to_le_bytes());
        for i in 0..FEATURE_N {
            t[f + 6 + i] = self.cfg.features.byte(i);
        }
        // firmware_max_known_feature
        t[f + 6 + 3 * FEATURE_N..f + 8 + 3 * FEATURE_N].copy_from_slice(&22u16.to_le_bytes());
        // Heartbeat.
        let h = HEARTBEAT_AT;
        t[h..h + 2].copy_from_slice(&SECTION_HEARTBEAT.to_le_bytes());
        t[h + 2..h + 4].copy_from_slice(&(SOFT_RESET_AT as u16).to_le_bytes());
        // Soft reset (last).
        let s = SOFT_RESET_AT;
        t[s..s + 2].copy_from_slice(&SECTION_SOFT_RESET.to_le_bytes());
        t
    }

    // ------------------------------------------------------------------
    // Inspection
    // ------------------------------------------------------------------

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// In PQI mode?
    #[must_use]
    pub fn pqi_mode(&self) -> bool {
        self.mode == Mode::Pqi
    }
    /// Every IU executed so far.
    #[must_use]
    pub fn executed(&self) -> &[Executed] {
        &self.executed
    }
    /// The operational queues: (inbound ids, outbound ids).
    #[must_use]
    pub fn queues(&self) -> (Vec<u16>, Vec<u16>) {
        (
            self.iqs
                .iter()
                .filter(|q| q.id != ADMIN)
                .map(|q| q.id)
                .collect(),
            self.oqs
                .iter()
                .filter(|q| q.id != ADMIN)
                .map(|q| q.id)
                .collect(),
        )
    }
    /// Is inbound queue `id` an AIO queue?
    #[must_use]
    pub fn is_aio_queue(&self, id: u16) -> bool {
        self.iqs.iter().any(|q| q.id == id && q.aio)
    }
    /// The MSI-X vector of outbound queue `id`.
    #[must_use]
    pub fn vector_of(&self, id: u16) -> Option<u16> {
        self.oqs.iter().find(|q| q.id == id).map(|q| q.vector)
    }
    /// Events acknowledged: (type, id).
    #[must_use]
    pub fn acked(&self) -> &[(u8, u16)] {
        &self.acked
    }
    /// Event routes SET VENDOR EVENT CONFIG left: (type, queue id).
    #[must_use]
    pub fn event_routes(&self) -> &[(u8, u16)] {
        &self.event_routes
    }
    /// Cache flushes, by `shutdown_event`.
    #[must_use]
    pub fn flushes(&self) -> &[u8] {
        &self.flushes
    }
    /// The BMIC diag options.
    #[must_use]
    pub fn diag_options(&self) -> u32 {
        self.diag_options
    }
    /// `SIS_TRIGGER_SHUTDOWN` was rung; the shutdown reason register.
    #[must_use]
    pub fn shutdown(&self) -> (bool, u32) {
        (self.shutdown, self.shutdown_reason)
    }
    /// Soft resets and PQI hard resets seen.
    #[must_use]
    pub fn resets(&self) -> (u32, u32) {
        (self.soft_resets, self.pqi_resets)
    }
    /// Firmware features enabled in the configuration table.
    #[must_use]
    pub fn features_enabled(&self) -> Features {
        let at = FEATURES_AT + 6 + 2 * FEATURE_N;
        Features::from_bytes([self.table[at], self.table[at + 1], self.table[at + 2]])
    }
    /// Commands fetched and not yet completed.
    #[must_use]
    pub fn pending(&self) -> usize {
        self.pending.len()
    }
    /// Interrupts in INTx mode?
    #[must_use]
    pub fn intx(&self) -> bool {
        self.intx
    }
    /// Logical volume `v`'s target.
    #[must_use]
    pub fn volume(&self, v: u8) -> &ScsiModel {
        &self.volumes[usize::from(v)]
    }
    /// Logical volume `v`'s target, mutably.
    pub fn volume_mut(&mut self, v: u8) -> &mut ScsiModel {
        &mut self.volumes[usize::from(v)]
    }
    /// Physical drive `d`'s target.
    #[must_use]
    pub fn drive(&self, d: u8) -> &ScsiModel {
        &self.drives[usize::from(d)]
    }

    /// Make a fault happen.
    pub fn inject(&mut self, cx: &mut Ctx, f: Inject) {
        match f {
            Inject::Panic { code } => {
                self.panic = Some(code);
                self.mailbox[7] = code;
            }
            Inject::HeartbeatStall => self.heartbeat_stalled = Some(self.heartbeat_counter()),
            Inject::Hang => self.hang = true,
            Inject::Unhang => {
                self.hang = false;
                for p in &mut self.pending {
                    p.hold = false;
                }
            }
            Inject::AioPathDisabled => self.aio_disabled_next = true,
            Inject::Tmf(c) => self.tmf_code = Some(c),
            Inject::AdminStatus { function, status } => {
                self.admin_status = Some((function, status));
            }
            Inject::SisStatus { cmd, status } => self.sis_status = Some((cmd, status)),
            Inject::ProducerIndex { oq, pi } => {
                if let Some(q) = self.oqs.iter().find(|q| q.id == oq) {
                    cx.write_u32_le(BusAddr(q.pi_addr), pi);
                }
            }
            Inject::VendorStatus(s) => self.vendor_status = Some(s),
            Inject::Event {
                event_type,
                event_id,
            } => {
                let Some(&(_, oq)) = self.event_routes.iter().find(|r| r.0 == event_type) else {
                    return;
                };
                let e = EventResponse {
                    event_type,
                    ack: true,
                    event_id,
                    additional: 0,
                    data: 0,
                };
                self.post(cx, oq, &e.encode());
            }
        }
    }

    /// Leave the bus: every register read is all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    // ------------------------------------------------------------------
    // Time
    // ------------------------------------------------------------------

    fn heartbeat_counter(&self) -> u32 {
        self.heartbeat_stalled
            .unwrap_or_else(|| (self.now.since(Instant::ZERO).as_secs()) as u32)
    }

    fn advance(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        self.now = now.max(self.now);
        if let Some(t) = self.doorbell_clear_at
            && now >= t
        {
            self.doorbell_clear_at = None;
            self.doorbell_bits_done(t);
        }
        if let Some((t, cmd)) = self.sis_done_at
            && now >= t
        {
            self.sis_done_at = None;
            self.sis_complete(cx, cmd);
        }
        if let Some(t) = self.pqi_ready_at
            && now >= t
        {
            self.pqi_ready_at = None;
            self.mode = Mode::Pqi;
            self.pqi_ready = true;
            self.function_status = PQI_STATUS_IDLE;
        }
        if let Some(t) = self.admin_ready_at
            && now >= t
        {
            self.admin_ready_at = None;
            self.function_status = PQI_STATUS_IDLE;
        }
        if let Some(t) = self.reset_done_at
            && now >= t
        {
            self.reset_done_at = None;
            self.reset_reg = (self.reset_reg & !(7 << 5)) | PQI_RESET_ACTION_COMPLETED << 5;
        }
        // Deliver due completions in order, as the outbound queues allow.
        let mut i = 0;
        while i < self.pending.len() {
            let p = &self.pending[i];
            if p.hold || p.at > now {
                i += 1;
                continue;
            }
            if !self.oq_has_room(p.oq) {
                i += 1;
                continue;
            }
            let p = self.pending.remove(i).unwrap();
            self.deliver(cx, &p);
        }
    }

    fn next_wake(&self) -> Option<Instant> {
        let mut w: Option<Instant> = None;
        let now = self.now;
        let mut take = |t: Instant| {
            if t > now {
                w = Some(w.map_or(t, |x: Instant| x.min(t)));
            }
        };
        for t in [
            self.doorbell_clear_at,
            self.sis_done_at.map(|x| x.0),
            self.pqi_ready_at,
            self.admin_ready_at,
            self.reset_done_at,
            self.kernel_up_at,
        ]
        .into_iter()
        .flatten()
        {
            take(t);
        }
        for p in &self.pending {
            if !p.hold {
                take(p.at);
            }
        }
        w
    }

    // ------------------------------------------------------------------
    // SIS
    // ------------------------------------------------------------------

    fn kernel_up(&self) -> bool {
        self.kernel_up_at.is_some_and(|t| self.now >= t)
    }

    fn sis_status_word(&self) -> u32 {
        let mut s = SisStatus(0);
        if self.kernel_up() && !self.shutdown {
            s = s.with(SisStatus::KERNEL_UP, 1);
        }
        if self.panic.is_some() {
            s = s.with(SisStatus::KERNEL_PANIC, 1);
        }
        s.0
    }

    fn doorbell_write(&mut self, cx: &mut Ctx, v: u32) {
        if v & SIS_CMD_READY != 0 {
            let cmd = self.mailbox[0];
            self.sis_done_at = Some((self.now + self.cfg.sis_latency, cmd));
            cx.wake_at(self.now + self.cfg.sis_latency);
        }
        if v & SIS_TRIGGER_SHUTDOWN != 0 {
            self.shutdown = true;
        }
        if v & SIS_SOFT_RESET != 0 {
            self.soft_resets += 1;
            self.reset_to_sis();
            self.kernel_up_at = Some(self.now + self.cfg.boot);
        }
        let bits =
            v & (SIS_REENABLE_SIS_MODE | SIS_ENABLE_MSIX | SIS_ENABLE_INTX | SIS_PQI_RESET_QUIESCE);
        if bits != 0 {
            self.host_to_ctrl |= bits;
            let t = self.now + self.cfg.doorbell_latency;
            self.doorbell_clear_at = Some(t);
            cx.wake_at(t);
        }
    }

    fn doorbell_bits_done(&mut self, at: Instant) {
        let bits = core::mem::take(&mut self.host_to_ctrl);
        if bits & SIS_REENABLE_SIS_MODE != 0 {
            self.reset_to_sis();
            self.kernel_up_at = Some(at);
        }
        if bits & SIS_ENABLE_INTX != 0 {
            self.intx = true;
            self.msix = false;
        }
        if bits & SIS_ENABLE_MSIX != 0 {
            self.msix = true;
            self.intx = false;
        }
    }

    fn reset_to_sis(&mut self) {
        self.mode = Mode::Sis;
        self.pqi_ready = false;
        self.pqi_ready_at = None;
        self.drop_queues();
        self.error_buffer = None;
        self.reset_reg = 0;
    }

    fn drop_queues(&mut self) {
        self.iqs.clear();
        self.oqs.clear();
        self.index_regs.clear();
        self.pending.clear();
        self.event_routes.clear();
    }

    fn sis_complete(&mut self, cx: &mut Ctx, cmd: u32) {
        self.ctrl_to_host |= SIS_CMD_COMPLETE;
        if let Some((c, st)) = self.sis_status
            && c == cmd
        {
            self.sis_status = None;
            self.mailbox[0] = st;
            return;
        }
        self.mailbox[0] = SIS_CMD_STATUS_SUCCESS;
        match cmd {
            SIS_CMD_GET_ADAPTER_PROPERTIES => {
                self.mailbox[1] = self.cfg.properties;
                self.mailbox[4] = self.cfg.extended_properties;
            }
            SIS_CMD_GET_PQI_CAPABILITIES => {
                self.mailbox[1] = self.cfg.max_sg_entries;
                self.mailbox[2] = self.cfg.max_transfer_size;
                self.mailbox[3] = self.cfg.max_outstanding;
                self.mailbox[4] = CONFIG_TABLE as u32;
                self.mailbox[5] = CONFIG_TABLE_LEN as u32;
            }
            SIS_CMD_INIT_BASE_STRUCT_ADDRESS => {
                let addr = u64::from(self.mailbox[1]) | u64::from(self.mailbox[2]) << 32;
                let mut b = [0u8; 24];
                cx.read(BusAddr(addr), &mut b);
                let s = BaseStruct::parse(&b[..]);
                if s.revision != regs::SIS_BASE_STRUCT_REVISION
                    || s.element_length as usize != ERROR_ELEMENT_BYTES
                {
                    self.mailbox[0] = 0x2;
                    return;
                }
                self.error_buffer = Some((s.error_buffer, s.elements));
                self.pqi_ready_at = Some(self.now + self.cfg.pqi_mode_latency);
                cx.wake_at(self.now + self.cfg.pqi_mode_latency);
            }
            _ => self.mailbox[0] = 0x2,
        }
    }

    // ------------------------------------------------------------------
    // Registers
    // ------------------------------------------------------------------

    fn pqi_reg_read(&mut self, off: usize) -> u32 {
        if off >= INDEX_REGS {
            return 0;
        }
        if !self.pqi_ready {
            return 0;
        }
        match off {
            0x0 => PQI_DEVICE_SIGNATURE as u32,
            0x4 => (PQI_DEVICE_SIGNATURE >> 32) as u32,
            0x8 => u32::from(self.function_status),
            0x10 => 16 | 64 << 8 | 4 << 16 | 4 << 24,
            0x14 => u32::from(self.cfg.max_reset_timeout),
            0x18 => {
                if self.intx && !self.intx_masked && self.any_oq_pending() {
                    PQI_LEGACY_INTX_PENDING
                } else {
                    0
                }
            }
            0x1c | 0x20 => u32::from(self.intx_masked),
            0x40 => {
                if self.admin_ready() {
                    PQI_DEVICE_STATE_ADMIN_QUEUE_PAIR_READY
                } else {
                    PQI_DEVICE_STATE_ALL_REGISTERS_READY
                }
            }
            0x48 => (INDEX_REGS + 4 * self.index_of(IndexReg::AdminIqPi).unwrap_or(0)) as u32,
            0x50 => (INDEX_REGS + 4 * self.index_of(IndexReg::AdminOqCi).unwrap_or(0)) as u32,
            0x58..=0x77 => {
                let i = (off - 0x58) / 8;
                let v = self.admin_addrs[i];
                if off.is_multiple_of(8) {
                    v as u32
                } else {
                    (v >> 32) as u32
                }
            }
            0x78 => self.admin_params,
            0x90 => self.reset_reg,
            _ => 0,
        }
    }

    fn admin_ready(&self) -> bool {
        self.iqs.iter().any(|q| q.id == ADMIN)
    }

    fn index_of(&self, r: IndexReg) -> Option<usize> {
        self.index_regs.iter().position(|x| *x == r)
    }

    fn new_index(&mut self, r: IndexReg) -> Option<u64> {
        if let Some(i) = self.index_of(r) {
            return Some((INDEX_REGS + 4 * i) as u64);
        }
        if self.index_regs.len() >= MAX_INDEX_REGS {
            return None;
        }
        self.index_regs.push(r);
        Some((INDEX_REGS + 4 * (self.index_regs.len() - 1)) as u64)
    }

    fn pqi_reg_write(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off >= INDEX_REGS {
            let i = (off - INDEX_REGS) / 4;
            match self.index_regs.get(i).copied() {
                Some(IndexReg::AdminIqPi) => self.iq_pi(cx, ADMIN, v),
                Some(IndexReg::IqPi(id)) => self.iq_pi(cx, id, v),
                Some(IndexReg::AdminOqCi) => self.oq_ci(cx, ADMIN, v),
                Some(IndexReg::OqCi(id)) => self.oq_ci(cx, id, v),
                None => {}
            }
            return;
        }
        if self.mode != Mode::Pqi {
            return;
        }
        match off {
            0x8 => {
                if v as u8 == PQI_CREATE_ADMIN_QUEUE_PAIR {
                    self.create_admin(cx);
                }
            }
            0x1c => {
                if v & PQI_LEGACY_INTX_MASK != 0 {
                    self.intx_masked = true;
                }
            }
            0x20 => {
                if v & PQI_LEGACY_INTX_MASK != 0 {
                    self.intx_masked = false;
                }
            }
            0x58..=0x77 => {
                let i = (off - 0x58) / 8;
                let cur = self.admin_addrs[i];
                self.admin_addrs[i] = if off.is_multiple_of(8) {
                    (cur & !0xffff_ffff) | u64::from(v)
                } else {
                    (cur & 0xffff_ffff) | u64::from(v) << 32
                };
            }
            0x78 => self.admin_params = v,
            0x90 if (v >> 5) & 7 == PQI_RESET_ACTION_RESET => {
                self.pqi_resets += 1;
                self.reset_reg = v;
                self.drop_queues();
                let t = self.now + self.cfg.reset_latency;
                self.reset_done_at = Some(t);
                cx.wake_at(t);
            }
            _ => {}
        }
    }

    fn create_admin(&mut self, cx: &mut Ctx) {
        let [iq, oq, iq_ci, oq_pi] = self.admin_addrs;
        let iq_n = self.admin_params & 0xff;
        let oq_n = (self.admin_params >> 8) & 0xff;
        let vector = (self.admin_params >> 16) as u16;
        self.iqs.retain(|q| q.id != ADMIN);
        self.oqs.retain(|q| q.id != ADMIN);
        self.iqs.push(Iq {
            id: ADMIN,
            elements: iq,
            ci_addr: iq_ci,
            count: iq_n.max(2),
            element_bytes: 64,
            ci: 0,
            aio: false,
        });
        self.oqs.push(Oq {
            id: ADMIN,
            elements: oq,
            pi_addr: oq_pi,
            count: oq_n.max(2),
            element_bytes: 64,
            pi: 0,
            ci: 0,
            vector,
        });
        let _ = self.new_index(IndexReg::AdminIqPi);
        let _ = self.new_index(IndexReg::AdminOqCi);
        self.function_status = PQI_CREATE_ADMIN_QUEUE_PAIR;
        let t = self.now + self.cfg.admin_latency;
        self.admin_ready_at = Some(t);
        cx.wake_at(t);
    }

    fn config_table_read(&self, off: usize) -> u32 {
        let mut b = [0u8; 4];
        for (i, x) in b.iter_mut().enumerate() {
            let o = off + i;
            *x = if (HEARTBEAT_AT + 4..HEARTBEAT_AT + 8).contains(&o) && self.cfg.heartbeat {
                self.heartbeat_counter().to_le_bytes()[o - HEARTBEAT_AT - 4]
            } else {
                self.table.get(o).copied().unwrap_or(0)
            };
        }
        u32::from_le_bytes(b)
    }

    // ------------------------------------------------------------------
    // Queues
    // ------------------------------------------------------------------

    fn any_oq_pending(&self) -> bool {
        self.oqs.iter().any(|q| q.pi != q.ci)
    }

    fn oq_has_room(&self, id: u16) -> bool {
        self.oqs
            .iter()
            .find(|q| q.id == id)
            .is_none_or(|q| (q.pi + 1) % q.count != q.ci)
    }

    fn oq_ci(&mut self, cx: &mut Ctx, id: u16, v: u32) {
        if let Some(q) = self.oqs.iter_mut().find(|q| q.id == id)
            && v < q.count
        {
            q.ci = v;
        }
        // Room may have opened for held-back completions.
        self.advance(cx);
    }

    /// Write `bytes` as the next element of outbound queue `id`.
    fn post(&mut self, bus: &mut Bus, id: u16, bytes: &[u8]) {
        let Some(q) = self.oqs.iter_mut().find(|q| q.id == id) else {
            return;
        };
        let at = q.elements + u64::from(q.pi) * q.element_bytes as u64;
        let mut e = vec![0u8; q.element_bytes];
        let n = bytes.len().min(e.len());
        e[..n].copy_from_slice(&bytes[..n]);
        bus.write(BusAddr(at), &e);
        q.pi = (q.pi + 1) % q.count;
        bus.write_u32_le(BusAddr(q.pi_addr), q.pi);
    }

    fn deliver(&mut self, cx: &mut Ctx, p: &Pending) {
        if let Some((descs, data)) = &p.data_in {
            scatter(cx, descs, data);
        }
        if let Some((index, e)) = &p.error
            && let Some((base, n)) = self.error_buffer
            && u32::from(*index) < n
        {
            cx.write(
                BusAddr(base + u64::from(*index) * ERROR_ELEMENT_BYTES as u64),
                e,
            );
        }
        self.post(cx, p.oq, &p.response);
    }

    fn schedule(&mut self, cx: &mut Ctx, p: Pending) {
        if !p.hold {
            cx.wake_at(p.at);
        }
        self.pending.push_back(p);
    }

    fn iq_pi(&mut self, cx: &mut Ctx, id: u16, pi: u32) {
        let Some(i) = self.iqs.iter().position(|q| q.id == id) else {
            return;
        };
        let q = self.iqs[i];
        if pi >= q.count {
            return;
        }
        let mut ci = q.ci;
        while ci != pi {
            // Fetch the IU at `ci`, spanning elements.
            let mut first = vec![0u8; q.element_bytes];
            cx.read(
                BusAddr(q.elements + u64::from(ci) * q.element_bytes as u64),
                &mut first,
            );
            let h = IuHeader::parse(&first[..]);
            let total = h.total().max(PQI_REQUEST_HEADER_LENGTH);
            let n = total.div_ceil(q.element_bytes) as u32;
            let mut iu = Vec::with_capacity(n as usize * q.element_bytes);
            for k in 0..n {
                let slot = (ci + k) % q.count;
                let mut e = vec![0u8; q.element_bytes];
                cx.read(
                    BusAddr(q.elements + u64::from(slot) * q.element_bytes as u64),
                    &mut e,
                );
                iu.extend_from_slice(&e);
            }
            iu.truncate(total.max(q.element_bytes));
            ci = (ci + n) % q.count;
            if id == ADMIN {
                self.admin_iu(cx, &iu);
            } else {
                self.operational_iu(cx, id, q.aio, &iu);
            }
        }
        if let Some(q) = self.iqs.iter_mut().find(|q| q.id == id) {
            q.ci = ci;
            cx.write_u32_le(BusAddr(q.ci_addr), ci);
        }
    }

    // ------------------------------------------------------------------
    // Admin
    // ------------------------------------------------------------------

    fn admin_iu(&mut self, cx: &mut Ctx, iu: &[u8]) {
        let f = iu.get(10).copied().unwrap_or(0xff);
        self.executed.push(Executed {
            iu: PQI_REQUEST_IU_GENERAL_ADMIN,
            iq: ADMIN,
            request_id: 0,
            op: f,
            descriptors: 0,
        });
        let mut status = 0u8;
        let mut index_offset = 0u64;
        match AdminRequest::parse(iu) {
            None => status = 1,
            Some(r) => {
                if let Some((func, st)) = self.admin_status
                    && func == r.function()
                {
                    self.admin_status = None;
                    status = st;
                } else {
                    match self.admin_request(cx, r) {
                        Ok(off) => index_offset = off,
                        Err(st) => status = st,
                    }
                }
            }
        }
        let resp = AdminResponse {
            iu_type: PQI_RESPONSE_IU_GENERAL_ADMIN,
            iu_length: PQI_GENERAL_ADMIN_IU_LENGTH,
            function: f,
            status,
            index_offset,
        };
        let p = Pending {
            at: self.now + self.cfg.admin_latency,
            oq: ADMIN,
            response: resp.encode().to_vec(),
            hold: false,
            target: None,
            request_id: 0,
            data_in: None,
            error: None,
        };
        self.schedule(cx, p);
    }

    fn admin_request(&mut self, cx: &mut Ctx, r: AdminRequest) -> Result<u64, u8> {
        let cap = self.cfg.capability;
        match r {
            AdminRequest::ReportDeviceCapability { buffer } => {
                let c = cap.encode();
                let n = (buffer.len as usize).min(c.len());
                cx.write(buffer.addr, &c[..n]);
                Ok(0)
            }
            AdminRequest::CreateIq {
                id,
                elements,
                ci,
                count,
            } => {
                if id == ADMIN
                    || self.iqs.iter().any(|q| q.id == id)
                    || count < 2
                    || count > cap.max_elements_per_iq
                    || id > cap.max_inbound_queues
                {
                    return Err(1);
                }
                self.iqs.push(Iq {
                    id,
                    elements,
                    ci_addr: ci,
                    count: u32::from(count),
                    element_bytes: 128,
                    ci: 0,
                    aio: false,
                });
                self.new_index(IndexReg::IqPi(id)).ok_or(2)
            }
            AdminRequest::CreateOq {
                id,
                elements,
                pi,
                count,
                element_bytes,
                int_msg_num,
            } => {
                if id == ADMIN
                    || self.oqs.iter().any(|q| q.id == id)
                    || count < 2
                    || count > cap.max_elements_per_oq
                    || id > cap.max_outbound_queues
                    || !(16..=64).contains(&element_bytes)
                {
                    return Err(1);
                }
                self.oqs.push(Oq {
                    id,
                    elements,
                    pi_addr: pi,
                    count: u32::from(count),
                    element_bytes: usize::from(element_bytes),
                    pi: 0,
                    ci: 0,
                    vector: int_msg_num,
                });
                self.new_index(IndexReg::OqCi(id)).ok_or(2)
            }
            AdminRequest::DeleteIq { id } => {
                let before = self.iqs.len();
                self.iqs.retain(|q| q.id != id || id == ADMIN);
                if self.iqs.len() == before {
                    return Err(1);
                }
                Ok(0)
            }
            AdminRequest::DeleteOq { id } => {
                let before = self.oqs.len();
                self.oqs.retain(|q| q.id != id || id == ADMIN);
                if self.oqs.len() == before {
                    return Err(1);
                }
                Ok(0)
            }
            AdminRequest::ChangeIqProperty { id, property } => {
                let Some(q) = self.iqs.iter_mut().find(|q| q.id == id) else {
                    return Err(1);
                };
                q.aio = property & smartpqi::wire::admin::PQI_IQ_PROPERTY_IS_AIO_QUEUE != 0;
                Ok(0)
            }
        }
    }

    // ------------------------------------------------------------------
    // Operational IUs
    // ------------------------------------------------------------------

    fn operational_iu(&mut self, cx: &mut Ctx, iq: u16, aio_queue: bool, iu: &[u8]) {
        let h = IuHeader::parse(iu);
        match h.iu_type {
            PQI_REQUEST_IU_RAID_PATH_IO if !aio_queue => self.raid_iu(cx, iq, iu),
            PQI_REQUEST_IU_AIO_PATH_IO if aio_queue => self.aio_iu(cx, iq, iu),
            PQI_REQUEST_IU_TASK_MANAGEMENT => self.tmf_iu(cx, iq, iu),
            PQI_REQUEST_IU_REPORT_VENDOR_EVENT_CONFIG | PQI_REQUEST_IU_SET_VENDOR_EVENT_CONFIG => {
                self.event_config_iu(cx, iq, iu);
            }
            PQI_REQUEST_IU_ACKNOWLEDGE_VENDOR_EVENT => {
                let e = EventResponse::parse(iu);
                self.acked.push((e.event_type, e.event_id));
                self.executed.push(Executed {
                    iu: h.iu_type,
                    iq,
                    request_id: 0,
                    op: e.event_type,
                    descriptors: 0,
                });
            }
            PQI_REQUEST_IU_VENDOR_GENERAL => self.vendor_iu(cx, iq, iu),
            t => self.executed.push(Executed {
                iu: t,
                iq,
                request_id: 0,
                op: 0xff,
                descriptors: 0,
            }),
        }
    }

    fn response(&self, oq: u16, iu_type: u8, request_id: u16, word10: u16, tail: u32) -> Pending {
        Pending {
            at: self.now + self.cfg.io_latency,
            oq,
            response: Response {
                iu_type,
                request_id,
                word10,
                tail,
            }
            .encode()
            .to_vec(),
            hold: false,
            target: None,
            request_id,
            data_in: None,
            error: None,
        }
    }

    /// The IU's descriptors, the chain followed.
    fn descriptors(cx: &Bus, iu: &[u8], n: u32) -> Vec<SgDescriptor> {
        let mut out = Vec::new();
        for k in 0..n as usize {
            let at = SG_OFFSET + k * SG_BYTES;
            if at + SG_BYTES > iu.len() {
                break;
            }
            let d = SgDescriptor::parse(iu, at);
            if d.flags & CISS_SG_CHAIN != 0 {
                let m = d.length as usize / SG_BYTES;
                let mut chain = vec![0u8; m * SG_BYTES];
                cx.read(BusAddr(d.address), &mut chain);
                for j in 0..m {
                    out.push(SgDescriptor::parse(&chain[..], j * SG_BYTES));
                }
            } else {
                out.push(d);
            }
        }
        out
    }

    fn raid_iu(&mut self, cx: &mut Ctx, iq: u16, iu: &[u8]) {
        let (r, h) = RaidRequest::parse(iu);
        self.executed.push(Executed {
            iu: PQI_REQUEST_IU_RAID_PATH_IO,
            iq,
            request_id: h.request_id,
            op: r.cdb.bytes[0],
            descriptors: h.descriptors,
        });
        let descs = Self::descriptors(cx, iu, h.descriptors);
        let len = r.buffer_length as usize;
        let data_out = if r.direction == Direction::Write || r.direction == Direction::Both {
            gather(cx, &descs, len)
        } else {
            Vec::new()
        };
        let reply = if r.lun.is_controller() {
            self.controller_cmd(cx, &r.cdb.bytes, &data_out, len)
        } else {
            self.scsi(r.lun, r.ml_lun, &r.cdb.bytes, &data_out)
        };
        let mut p = self.response(
            h.response_queue,
            PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS,
            h.request_id,
            h.error_index,
            0,
        );
        p.target = Some(r.lun);
        p.hold = self.hang && !r.lun.is_controller();
        let reads = r.direction == Direction::Read || r.direction == Direction::Both;
        let n = reply.data.len().min(len);
        if reads && n > 0 {
            p.data_in = Some((descs, reply.data[..n].to_vec()));
        }
        let ok = reply.status == Status::Good;
        if !ok || (reads && n < len) {
            let info = RaidErrorInfo {
                data_out_result: if ok {
                    data_result::UNDERFLOW
                } else {
                    data_result::GOOD
                },
                status: reply.status.raw(),
                sense_data_length: reply.sense.len() as u16,
                data_in_transferred: n as u32,
                data_out_transferred: n as u32,
                ..RaidErrorInfo::default()
            };
            let mut e = info.encode().to_vec();
            e.extend_from_slice(&reply.sense);
            p.error = Some((h.error_index, e));
            p.response = Response {
                iu_type: PQI_RESPONSE_IU_RAID_PATH_IO_ERROR,
                request_id: h.request_id,
                word10: h.error_index,
                tail: 0,
            }
            .encode()
            .to_vec();
        }
        self.schedule(cx, p);
    }

    fn aio_iu(&mut self, cx: &mut Ctx, iq: u16, iu: &[u8]) {
        let (r, h) = AioRequest::parse(iu);
        self.executed.push(Executed {
            iu: PQI_REQUEST_IU_AIO_PATH_IO,
            iq,
            request_id: h.request_id,
            op: r.cdb.bytes[0],
            descriptors: h.descriptors,
        });
        if self.aio_disabled_next {
            self.aio_disabled_next = false;
            let p = self.response(
                h.response_queue,
                PQI_RESPONSE_IU_AIO_PATH_DISABLED,
                h.request_id,
                h.error_index,
                0,
            );
            self.schedule(cx, p);
            return;
        }
        let d = r.handle.wrapping_sub(AIO_HANDLE_BASE);
        let descs = Self::descriptors(cx, iu, h.descriptors);
        let len = r.buffer_length as usize;
        // The AIO direction is the device's: READ means data to the device.
        let writes = r.direction == Direction::Read;
        let data_out = if writes {
            gather(cx, &descs, len)
        } else {
            Vec::new()
        };
        let reply = if d < u32::from(self.cfg.drives) && self.cfg.aio {
            let lun = (r.lun >> 8) as u8;
            self.scsi(drive_addr(d as u8), lun, &r.cdb.bytes, &data_out)
        } else {
            Reply::invalid_device()
        };
        let mut p = self.response(
            h.response_queue,
            PQI_RESPONSE_IU_AIO_PATH_IO_SUCCESS,
            h.request_id,
            h.error_index,
            0,
        );
        p.target = Some(drive_addr(d as u8));
        p.hold = self.hang;
        let n = reply.data.len().min(len);
        if !writes && n > 0 {
            p.data_in = Some((descs, reply.data[..n].to_vec()));
        }
        let info = if reply.invalid_device {
            Some(AioErrorInfo {
                status: aio_status::INVALID_DEVICE,
                service_response: aio_service::FAILURE,
                ..AioErrorInfo::default()
            })
        } else if reply.status != Status::Good {
            Some(AioErrorInfo {
                status: reply.status.raw(),
                service_response: aio_service::COMPLETE,
                data_present: !reply.sense.is_empty(),
                data_length: reply.sense.len() as u16,
                ..AioErrorInfo::default()
            })
        } else if !writes && n < len {
            Some(AioErrorInfo {
                status: aio_status::UNDERRUN,
                service_response: aio_service::FAILURE,
                residual_count: (len - n) as u32,
                ..AioErrorInfo::default()
            })
        } else {
            None
        };
        if let Some(info) = info {
            let mut e = info.encode().to_vec();
            e.extend_from_slice(&reply.sense);
            p.error = Some((h.error_index, e));
            p.response = Response {
                iu_type: PQI_RESPONSE_IU_AIO_PATH_IO_ERROR,
                request_id: h.request_id,
                word10: h.error_index,
                tail: 0,
            }
            .encode()
            .to_vec();
        }
        self.schedule(cx, p);
    }

    fn tmf_iu(&mut self, cx: &mut Ctx, iq: u16, iu: &[u8]) {
        let h = IuHeader::parse(iu);
        let (t, id) = TmfRequest::parse(iu);
        self.executed.push(Executed {
            iu: PQI_REQUEST_IU_TASK_MANAGEMENT,
            iq,
            request_id: id,
            op: t.function,
            descriptors: 0,
        });
        let code = self.tmf_code.take().unwrap_or(SOP_TMF_FUNCTION_SUCCEEDED);
        if code == SOP_TMF_FUNCTION_SUCCEEDED || code == 0 {
            // Abort everything queued for the LUN.
            for p in &mut self.pending {
                if p.target == Some(t.lun) {
                    p.hold = false;
                    p.at = self.now;
                    p.data_in = None;
                    let info = RaidErrorInfo {
                        data_out_result: data_result::ABORTED,
                        ..RaidErrorInfo::default()
                    };
                    let index = Response::parse(&p.response[..]).word10;
                    p.error = Some((index, info.encode().to_vec()));
                    p.response = Response {
                        iu_type: PQI_RESPONSE_IU_RAID_PATH_IO_ERROR,
                        request_id: p.request_id,
                        word10: index,
                        tail: 0,
                    }
                    .encode()
                    .to_vec();
                    cx.wake_at(self.now);
                }
            }
        }
        let p = self.response(
            h.response_queue_id,
            PQI_RESPONSE_IU_TASK_MANAGEMENT,
            id,
            0,
            u32::from(code) << 24,
        );
        self.schedule(cx, p);
    }

    fn event_config_iu(&mut self, cx: &mut Ctx, iq: u16, iu: &[u8]) {
        let h = IuHeader::parse(iu);
        let id = u16::from_le_bytes([iu[8], iu[9]]);
        let d = SgDescriptor::parse(iu, 16);
        self.executed.push(Executed {
            iu: h.iu_type,
            iq,
            request_id: id,
            op: 0,
            descriptors: 1,
        });
        let types: [u8; 9] = [0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0xfb, 0xfd, 0xfe];
        if h.iu_type == PQI_REQUEST_IU_REPORT_VENDOR_EVENT_CONFIG {
            let mut b = vec![0u8; 4 + types.len() * 4];
            b[2] = types.len() as u8;
            for (i, t) in types.iter().enumerate() {
                b[4 + i * 4] = *t;
            }
            let n = b.len().min(d.length as usize);
            cx.write(BusAddr(d.address), &b[..n]);
        } else {
            let mut hdr = [0u8; 4];
            cx.read(BusAddr(d.address), &mut hdr);
            let n = usize::from(hdr[2]).min((d.length as usize).saturating_sub(4) / 4);
            let mut b = vec![0u8; n * 4];
            cx.read(BusAddr(d.address + 4), &mut b);
            self.event_routes = (0..n)
                .map(|i| (b[i * 4], u16::from_le_bytes([b[i * 4 + 2], b[i * 4 + 3]])))
                .filter(|r| r.1 != 0)
                .collect();
        }
        let p = self.response(
            h.response_queue_id,
            PQI_RESPONSE_IU_GENERAL_MANAGEMENT,
            id,
            0,
            0,
        );
        self.schedule(cx, p);
    }

    fn vendor_iu(&mut self, cx: &mut Ctx, iq: u16, iu: &[u8]) {
        let h = IuHeader::parse(iu);
        let id = u16::from_le_bytes([iu[8], iu[9]]);
        self.executed.push(Executed {
            iu: h.iu_type,
            iq,
            request_id: id,
            op: iu[10],
            descriptors: 0,
        });
        let status = self.vendor_status.take().unwrap_or(0);
        if status == 0 {
            // Enable what the host requested and the firmware supports.
            let f = FEATURES_AT + 6;
            for i in 0..FEATURE_N {
                let req = self.table[f + FEATURE_N + i];
                self.table[f + 2 * FEATURE_N + i] = req & self.table[f + i];
            }
        }
        let p = self.response(
            h.response_queue_id,
            PQI_RESPONSE_IU_VENDOR_GENERAL,
            id,
            0,
            u32::from(status),
        );
        self.schedule(cx, p);
    }

    // ------------------------------------------------------------------
    // SCSI
    // ------------------------------------------------------------------

    fn scsi(&mut self, lun: LunAddr, ml_lun: u8, cdb: &[u8; 16], data_out: &[u8]) -> Reply {
        let target = if lun.0[3] == 0x40
            && usize::from(lun.0[0]) < self.volumes.len()
            && lun.0[1..3] == [0, 0]
            && lun.0[4..] == [0; 4]
        {
            Some(&mut self.volumes[usize::from(lun.0[0])])
        } else if lun.0[..6] == [0; 6] && lun.0[7] == 1 && usize::from(lun.0[6]) < self.drives.len()
        {
            Some(&mut self.drives[usize::from(lun.0[6])])
        } else {
            None
        };
        let Some(t) = target else {
            return Reply::check(SenseKey::IllegalRequest, 0x25, 0);
        };
        let len = cdb_len(cdb[0]);
        match t.execute(u64::from(ml_lun), &cdb[..len], data_out) {
            None => Reply::invalid_device(),
            Some(r) => Reply {
                status: r.status,
                data: r.data,
                sense: r.sense,
                invalid_device: false,
            },
        }
    }

    fn controller_cmd(
        &mut self,
        cx: &mut Ctx,
        cdb: &[u8; 16],
        data_out: &[u8],
        len: usize,
    ) -> Reply {
        let _ = cx;
        let good = |data: Vec<u8>| Reply {
            status: Status::Good,
            data,
            sense: Vec::new(),
            invalid_device: false,
        };
        match cdb[0] {
            CISS_REPORT_LOG => {
                let mut b = vec![0u8; 8];
                for v in 0..self.cfg.volumes {
                    let mut e = [0u8; 24];
                    e[..8].copy_from_slice(&volume_addr(v).0);
                    e[8] = 0xa0 | v;
                    b.extend_from_slice(&e);
                }
                let l = (b.len() - 8) as u32;
                b[..4].copy_from_slice(&l.to_be_bytes());
                good(b)
            }
            CISS_REPORT_PHYS => {
                let ext4 = cdb[1] == CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_4
                    && self
                        .features_enabled()
                        .contains(Features::RPL_EXTENDED_FORMAT_4_5);
                let es = if ext4 { 32 } else { 24 };
                let mut b = vec![0u8; 8];
                b[4] = if ext4 {
                    CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_4
                } else {
                    CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2
                };
                for d in 0..self.cfg.drives {
                    let mut e = vec![0u8; es];
                    e[..8].copy_from_slice(&drive_addr(d).0);
                    e[8..16]
                        .copy_from_slice(&(0x5000_c500_0000_0000u64 + u64::from(d)).to_be_bytes());
                    let t = if ext4 { 24 } else { 16 };
                    e[t] = SA_DEVICE_TYPE_SAS;
                    e[t + 1] = if self.cfg.aio {
                        CISS_REPORT_PHYS_DEV_FLAG_AIO_ENABLED
                    } else {
                        0
                    };
                    e[t + 2] = 1;
                    let handle = if self.cfg.aio {
                        AIO_HANDLE_BASE + u32::from(d)
                    } else {
                        0
                    };
                    e[t + 4..t + 8].copy_from_slice(&handle.to_le_bytes());
                    b.extend_from_slice(&e);
                }
                let l = (b.len() - 8) as u32;
                b[..4].copy_from_slice(&l.to_be_bytes());
                good(b)
            }
            BMIC_READ => match cdb[6] {
                BMIC_IDENTIFY_CONTROLLER => {
                    let id = IdentifyController {
                        logical_drives: self.cfg.volumes,
                        firmware_short: *b"1.00",
                        build: 42,
                        vendor: *b"Adaptec ",
                        product: *b"PURE SmartPQI   ",
                        extra_flags: 0,
                        mode: 0,
                        firmware_long: [0; 32],
                    };
                    good(id.encode().to_vec())
                }
                BMIC_SENSE_SUBSYSTEM_INFORMATION => {
                    let mut b = vec![0u8; SUBSYSTEM_SERIAL_OFFSET + 16];
                    b[SUBSYSTEM_SERIAL_OFFSET..].copy_from_slice(&self.cfg.serial);
                    good(b)
                }
                BMIC_SENSE_DIAG_OPTIONS => good(self.diag_options.to_le_bytes().to_vec()),
                BMIC_IDENTIFY_PHYSICAL_DEVICE => {
                    let index = u16::from(cdb[2]) | u16::from(cdb[9]) << 8;
                    if index >= u16::from(self.cfg.drives) {
                        return Reply::check(SenseKey::IllegalRequest, 0x24, 0);
                    }
                    let mut model = [b' '; 40];
                    model[..8].copy_from_slice(&self.cfg.disk.vendor);
                    model[8..24].copy_from_slice(&self.cfg.disk.product);
                    let p = IdentifyPhysical {
                        block_size: self.cfg.disk.block_len as u16,
                        total_blocks: self.cfg.disk.blocks as u32,
                        model,
                        box_on_bus: 1,
                        bay: index as u8,
                        device_type: SA_DEVICE_TYPE_SAS,
                        big_total_blocks: self.cfg.disk.blocks,
                        box_index: 0,
                        extra_flags: 0,
                        active_path: 0,
                        path_map: 1,
                        lun_count: 1,
                        queue_depth_limit: 32,
                        misc_flags: 0,
                    };
                    let mut b = vec![0u8; IDENTIFY_PHYSICAL_BYTES];
                    p.encode_into(&mut b);
                    good(b)
                }
                _ => Reply::check(SenseKey::IllegalRequest, 0x24, 0),
            },
            BMIC_WRITE => match cdb[6] {
                BMIC_FLUSH_CACHE => {
                    self.flushes.push(data_out.get(3).copied().unwrap_or(0));
                    good(Vec::new())
                }
                BMIC_SET_DIAG_OPTIONS => {
                    if data_out.len() >= 4 {
                        self.diag_options = u32::from_le_bytes([
                            data_out[0],
                            data_out[1],
                            data_out[2],
                            data_out[3],
                        ]);
                    }
                    good(Vec::new())
                }
                _ => Reply::check(SenseKey::IllegalRequest, 0x24, 0),
            },
            0x12 => {
                let inq = Inquiry {
                    peripheral_type: PeripheralType::from_raw(0x0c),
                    peripheral_qualifier: 0,
                    removable: false,
                    version: 5,
                    response_data_format: 2,
                    additional_length: 31,
                    vendor: *b"Adaptec ",
                    product: *b"PURE SmartPQI   ",
                    revision: *b"1.00",
                };
                let mut d = inq.to_bytes().to_vec();
                d.truncate(len);
                good(d)
            }
            _ => Reply::check(SenseKey::IllegalRequest, 0x20, 0),
        }
    }
}

/// What a target answered.
struct Reply {
    status: Status,
    data: Vec<u8>,
    sense: Vec<u8>,
    invalid_device: bool,
}

impl Reply {
    fn check(key: SenseKey, asc: u8, ascq: u8) -> Self {
        Self {
            status: Status::CheckCondition,
            data: Vec::new(),
            sense: scsi::fixed_sense(key, asc, ascq).to_vec(),
            invalid_device: false,
        }
    }
    fn invalid_device() -> Self {
        Self {
            status: Status::CheckCondition,
            data: Vec::new(),
            sense: Vec::new(),
            invalid_device: true,
        }
    }
}

/// The CDB length of `op` (SPC group code).
fn cdb_len(op: u8) -> usize {
    match op >> 5 {
        0 => 6,
        1 | 2 => 10,
        5 => 12,
        _ => 16,
    }
}

/// Collect `len` bytes of data-out from the descriptors.
fn gather(bus: &Bus, descs: &[SgDescriptor], len: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(len);
    for d in descs {
        if out.len() >= len {
            break;
        }
        let n = (d.length as usize).min(len - out.len());
        let mut b = vec![0u8; n];
        bus.read(BusAddr(d.address), &mut b);
        out.extend_from_slice(&b);
    }
    out
}

/// Spread `data` over the descriptors.
fn scatter(bus: &mut Bus, descs: &[SgDescriptor], data: &[u8]) {
    let mut at = 0;
    for d in descs {
        if at >= data.len() {
            break;
        }
        let n = (d.length as usize).min(data.len() - at);
        bus.write(BusAddr(d.address), &data[at..at + n]);
        at += n;
    }
}

impl DwordRegs for PqiModel {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        let _ = cx;
        match off {
            0x20 => self.host_to_ctrl,
            0x34 => self.intr_mask,
            0x9c => self.ctrl_to_host,
            0xb0 => self.scratch,
            0xb4 => self.cfg.product_id,
            0xbc => self.sis_status_word(),
            0xcc => self.shutdown_reason,
            0x1000..=0x101f => self.mailbox[(off - 0x1000) / 4],
            o if (PQI_DEVICE_REGISTERS_OFFSET..CONFIG_TABLE).contains(&o) => {
                self.pqi_reg_read(o - PQI_DEVICE_REGISTERS_OFFSET)
            }
            o if (CONFIG_TABLE..CONFIG_TABLE + CONFIG_TABLE_LEN).contains(&o) => {
                self.config_table_read(o - CONFIG_TABLE)
            }
            _ => 0,
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        match off {
            0x20 => self.doorbell_write(cx, v),
            0x34 => self.intr_mask = v,
            0xa0 => self.ctrl_to_host &= !v,
            0xb0 => self.scratch = v,
            0xcc => self.shutdown_reason = v,
            0x1000..=0x101f => self.mailbox[(off - 0x1000) / 4] = v,
            o if (PQI_DEVICE_REGISTERS_OFFSET..CONFIG_TABLE).contains(&o) => {
                self.pqi_reg_write(cx, o - PQI_DEVICE_REGISTERS_OFFSET, v);
            }
            o if (CONFIG_TABLE..CONFIG_TABLE + CONFIG_TABLE_LEN).contains(&o) => {
                let t = o - CONFIG_TABLE;
                // The host may write only the requested-features bytes and
                // host_max_known_feature.
                let f = FEATURES_AT + 6;
                for (i, b) in v.to_le_bytes().iter().enumerate() {
                    let at = t + i;
                    let req = (f + FEATURE_N..f + 2 * FEATURE_N).contains(&at);
                    let max = (f + 3 * FEATURE_N + 2..f + 3 * FEATURE_N + 4).contains(&at);
                    if req || max {
                        self.table[at] = *b;
                    }
                }
            }
            _ => {}
        }
    }
}

impl Device for PqiModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.advance(cx);
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.advance(cx);
        self.write_dwords(cx, offset, width, value);
        if let Some(t) = self.next_wake() {
            cx.wake_at(t);
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        self.advance(cx);
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        self.any_oq_pending()
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        let mut v: Vec<u16> = self
            .oqs
            .iter()
            .filter(|q| q.pi != q.ci)
            .map(|q| q.vector)
            .collect();
        v.sort_unstable();
        v.dedup();
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sis_status_comes_up_after_boot() {
        let mut m = PqiModel::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0x1000_0000));
        let s = m.mmio_read(&mut cx, 0xbc, Width::W32) as u32;
        assert!(!SisStatus(s).is_set(SisStatus::KERNEL_UP));
        let t = Instant::ZERO + Duration::from_millis(60);
        let s = m.mmio_read(cx.at(t), 0xbc, Width::W32) as u32;
        assert!(SisStatus(s).is_set(SisStatus::KERNEL_UP));
        assert_eq!(m.mmio_read(&mut cx, 0x4000, Width::W64), 0);
        m.vanish();
        assert_eq!(m.mmio_read(&mut cx, 0xbc, Width::W32), 0xffff_ffff);
    }

    #[test]
    fn heartbeat_counts_seconds_until_stalled() {
        let mut m = PqiModel::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0x1000_0000));
        let at = CONFIG_TABLE + HEARTBEAT_AT + 4;
        let t = Instant::ZERO + Duration::from_secs(3);
        assert_eq!(m.mmio_read(cx.at(t), at, Width::W32), 3);
        m.inject(&mut cx, Inject::HeartbeatStall);
        let t = Instant::ZERO + Duration::from_secs(9);
        assert_eq!(m.mmio_read(cx.at(t), at, Width::W32), 3);
    }
}
