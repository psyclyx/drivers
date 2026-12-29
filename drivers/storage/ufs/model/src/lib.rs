//! # halos-ufs-model
//!
//! A software UFS host controller (UFSHCI 3.1 / 4.0) with a UFS device
//! behind it, implementing [`sim::Device`], for exercising `halos-ufs`
//! against something that behaves like the hardware:
//!
//! * the UFSHCI register file: `CAP`, `MCQCAP`, `VER`, `IS` (RW1C), `IE`,
//!   `HCS`, `HCE` with a configurable enable latency, the UIC error code
//!   registers (clear on read), `UTRLBA`/`UTRLDBR`/`UTRLCLR`/`UTRLRSR`,
//!   `UTMRLBA`/`UTMRLDBR`/`UTMRLCLR`/`UTMRLRSR`, `UICCMD` + arguments, the
//!   MCQ global, per-queue configuration and operation/runtime registers;
//! * UIC commands: `DME_GET`/`SET` and the peer forms over local and peer
//!   attribute tables, `DME_LINK_STARTUP` (device present, lists ready, a
//!   LINERESET in `UECPA`), hibernate enter/exit and `PA_PWRMODE` changes
//!   with `UPMCRS`, `DME_RESET`/`DME_ENABLE`;
//! * the legacy transfer request list and MCQ submission/completion
//!   queues: UTRD decode, PRDT scatter/gather, OCS write-back or CQE
//!   posting, `UTRLCLR` and MCQ SQ stop/cleanup/start;
//! * task management: QUERY TASK, ABORT TASK, LOGICAL UNIT RESET and the
//!   task set functions against the requests the device is holding;
//! * the device: NOP OUT → NOP IN; query requests for the device,
//!   geometry, unit, string, interconnect, configuration, power and
//!   health descriptors, attributes and flags (`fDeviceInit` clears after
//!   a configurable number of reads); SCSI commands to normal LUs, answered by
//!   `halos-scsi-model`'s target (`lu0_blocks` blocks per unit of
//!   `1 << block_shift` bytes): this model only unwraps the COMMAND UPIU,
//!   moves data-out and data-in through the PRDT and wraps the status,
//!   residual and autosense into the RESPONSE UPIU;
//! * UFS-device START STOP UNIT, logical-unit readiness, per-region
//!   RPMB protocol framing and counters, including reset unit attentions;
//! * fault injection ([`Fault`]): UIC errors, fatal errors, held (never
//!   answered) requests, OCS errors, CHECK CONDITION, link startup
//!   failures, a stuck `fDeviceInit`, a stuck `HCE`, a failing power mode
//!   change, query response codes, and [`UfsModel::vanish`].
//!
//! [`qcom::QcomModel`] adds the QUniPro and QMP v3 windows, clock
//! provider, optional ICE register file and DUN inspection.
//! [`exynos::ExynosModel`] adds the vendor HCI, UniPro, PCS and PMA,
//! nexus registers and the extended KDN PRDT decoder. Both reuse the
//! same target and DMA engine. Neither model transforms payloads or
//! stores key material.
//!
//! The model decodes with `ufs::wire` (pure data code shared with the
//! driver); everything about *behaviour* is written here, from the
//! UFSHCI and UFS specifications, independently of the driver.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use hw::{BusAddr, Instant};
use scsi::{SenseKey, Status, fixed_sense};
use scsi_model::ScsiModel;
use sim::Ctx;
use sim::regfile::DwordRegs;
use sim::{Bus, Device, Presence, Width};
use ufs::regs::{self, mcq_cfg, mcq_opr, upmcrs};
use ufs::wire::desc::{
    self, DeviceDesc, GeometryDesc, UnitDesc, attr_idn, desc_idn, flag_idn, query_opcode,
    query_result,
};
use ufs::wire::uic::{self, attr, opcode as uic_op, pwr_mode};
use ufs::wire::upiu::{
    self, Header, Query, TaskRequest, TaskResponse, tm_function, tm_response, trans,
};
use ufs::wire::utrd::{
    CQE_SIZE, CqEntry, PRDT_ENTRY_SIZE, UTMRD_REQ_OFFSET, UTMRD_RSP_OFFSET, UTMRD_SIZE,
    UTP_CMD_TYPE_NULLIFIED, UTRD_SIZE, Utrd, ocs,
};

pub mod exynos;
mod maintenance;
pub mod qcom;
mod service;
pub use maintenance::{Booster, Boot, Features};

/// Byte offset of queue 0's MCQ operation/runtime block; queue `i`'s is
/// `OPR_BASE + OPR_STRIDE * i`. Inside a block: SQ doorbell at +0x00, SQ
/// interrupt status at +0x14, CQ doorbell at +0x1C, CQ interrupt status
/// at +0x24 (the layout Linux's QEMU and Intel glue use).
pub const OPR_BASE: usize = 0x1000;
/// Bytes between queues' operation/runtime blocks.
pub const OPR_STRIDE: usize = 0x30;
/// `MCQCAP.QCFGPTR` the model reports (queue configuration at 0x400).
pub const QCFGPTR: u32 = 2;
/// Size of the register region the model decodes.
pub const BAR_SIZE: usize = 0x2000;

/// Register offsets the model decodes, from the driver's `regs` (never
/// retyped as hex).
mod off {
    use ufs::regs::{self, mcq_cfg, mcq_opr};

    pub(super) const CAP: usize = regs::REG_CONTROLLER_CAPABILITIES.offset;
    pub(super) const MCQCAP: usize = regs::REG_MCQCAP.offset;
    pub(super) const VER: usize = regs::REG_UFS_VERSION.offset;
    pub(super) const AHIT: usize = regs::REG_AUTO_HIBERNATE_IDLE_TIMER.offset;
    pub(super) const IS: usize = regs::REG_INTERRUPT_STATUS.offset;
    pub(super) const IE: usize = regs::REG_INTERRUPT_ENABLE.offset;
    pub(super) const HCS: usize = regs::REG_CONTROLLER_STATUS.offset;
    pub(super) const HCE: usize = regs::REG_CONTROLLER_ENABLE.offset;
    pub(super) const UECPA: usize = regs::REG_UIC_ERROR_CODE_PHY_ADAPTER_LAYER.offset;
    pub(super) const UECDME: usize = regs::REG_UIC_ERROR_CODE_DME.offset;
    pub(super) const UTRIACR: usize = regs::REG_UTP_TRANSFER_REQ_INT_AGG_CONTROL.offset;
    pub(super) const UTRLBA: usize = regs::REG_UTP_TRANSFER_REQ_LIST_BASE_L.offset;
    pub(super) const UTRLBAU: usize = regs::REG_UTP_TRANSFER_REQ_LIST_BASE_H.offset;
    pub(super) const UTRLDBR: usize = regs::REG_UTP_TRANSFER_REQ_DOOR_BELL.offset;
    pub(super) const UTRLCLR: usize = regs::REG_UTP_TRANSFER_REQ_LIST_CLEAR.offset;
    pub(super) const UTRLRSR: usize = regs::REG_UTP_TRANSFER_REQ_LIST_RUN_STOP.offset;
    pub(super) const UTMRLBA: usize = regs::REG_UTP_TASK_REQ_LIST_BASE_L.offset;
    pub(super) const UTMRLBAU: usize = regs::REG_UTP_TASK_REQ_LIST_BASE_H.offset;
    pub(super) const UTMRLDBR: usize = regs::REG_UTP_TASK_REQ_DOOR_BELL.offset;
    pub(super) const UTMRLCLR: usize = regs::REG_UTP_TASK_REQ_LIST_CLEAR.offset;
    pub(super) const UTMRLRSR: usize = regs::REG_UTP_TASK_REQ_LIST_RUN_STOP.offset;
    pub(super) const UICCMD: usize = regs::REG_UIC_COMMAND.offset;
    pub(super) const UICARG1: usize = regs::REG_UIC_COMMAND_ARG_1.offset;
    pub(super) const UICARG2: usize = regs::REG_UIC_COMMAND_ARG_2.offset;
    pub(super) const UICARG3: usize = regs::REG_UIC_COMMAND_ARG_3.offset;
    pub(super) const MEM_CFG: usize = regs::REG_UFS_MEM_CFG.offset;
    pub(super) const MCQ_CFG: usize = regs::REG_UFS_MCQ_CFG.offset;

    // One queue's configuration block.
    pub(super) const SQATTR: usize = mcq_cfg::REG_SQATTR.offset;
    pub(super) const SQLBA: usize = mcq_cfg::REG_SQLBA.offset;
    pub(super) const SQUBA: usize = mcq_cfg::REG_SQUBA.offset;
    pub(super) const SQDAO: usize = mcq_cfg::REG_SQDAO.offset;
    pub(super) const SQISAO: usize = mcq_cfg::REG_SQISAO.offset;
    pub(super) const CQATTR: usize = mcq_cfg::REG_CQATTR.offset;
    pub(super) const CQLBA: usize = mcq_cfg::REG_CQLBA.offset;
    pub(super) const CQUBA: usize = mcq_cfg::REG_CQUBA.offset;
    pub(super) const CQDAO: usize = mcq_cfg::REG_CQDAO.offset;
    pub(super) const CQISAO: usize = mcq_cfg::REG_CQISAO.offset;

    // One queue's operation/runtime block in the model's layout: SQ
    // doorbells at +0x00, CQ doorbells at +0x1C, CQ interrupt status at +0x24.
    pub(super) const SQD: usize = 0x00;
    pub(super) const SQIS: usize = 0x14;
    pub(super) const CQD: usize = 0x1C;
    pub(super) const CQIS: usize = 0x24;
    pub(super) const SQHP: usize = SQD + mcq_opr::REG_SQHP.offset;
    pub(super) const SQTP: usize = SQD + mcq_opr::REG_SQTP.offset;
    pub(super) const SQRTC: usize = SQD + mcq_opr::REG_SQRTC.offset;
    pub(super) const SQCTI: usize = SQD + mcq_opr::REG_SQCTI.offset;
    pub(super) const SQRTS: usize = SQD + mcq_opr::REG_SQRTS.offset;
    pub(super) const CQHP: usize = CQD + mcq_opr::REG_CQHP.offset;
    pub(super) const CQTP: usize = CQD + mcq_opr::REG_CQTP.offset;
    pub(super) const CQISR: usize = CQIS + mcq_opr::REG_CQIS.offset;
    pub(super) const CQIE: usize = CQIS + mcq_opr::REG_CQIE.offset;
    pub(super) const MCQIACR: usize = CQIS + mcq_opr::REG_MCQIACR.offset;
}

/// Static controller and device properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Legacy transfer request slots (1..=32).
    pub nutrs: u8,
    /// Task management slots (1..=8).
    pub nutmrs: u8,
    /// `VER` (e.g. 0x310 for 3.1, 0x400, 0x410).
    pub version: u32,
    /// `CAP.MCQS`.
    pub mcq: bool,
    /// Hardware queues (`MCQCAP.MAXQ + 1`).
    pub mcq_queues: u8,
    /// `CAP.LSDBS`: legacy doorbell removed.
    pub lsdb_removed: bool,
    /// `CAP.64AS`.
    pub s64: bool,
    /// Time from writing `HCE` = 1 to it reading back 1.
    pub hce_latency: Duration,
    /// Time from writing `UICCMD` to completion.
    pub uic_latency: Duration,
    /// Time from a doorbell to a request's completion.
    pub cmd_latency: Duration,
    /// `READ FLAG(fDeviceInit)` replies that still say 1 after it is set.
    pub fdeviceinit_reads: u32,
    /// Connected lanes per direction.
    pub lanes: u32,
    /// `PA_MAXRXHSGEAR` on both sides (0: PWM only).
    pub max_hs_gear: u32,
    /// Optional descriptor fields and device maintenance behavior.
    pub features: Features,
    /// Normal logical units (same geometry, independent RAM disks).
    pub lus: u8,
    /// Advertise and enforce SCSI VPD limits for UNMAP.
    pub discard: Option<scsi::unmap::Limits>,
    /// VPD and command limit in logical blocks. Zero for unlimited.
    pub max_blocks: u32,
    /// RPMB capacities in 128 KiB units, one per region. Zero disables.
    pub rpmb_units: [u8; 4],
    /// Geometry descriptor maximum RPMB transfer, in frames.
    pub rpmb_io_size: u8,
    /// RPMB unit reports the advanced protocol, disabling legacy frames.
    pub advanced_rpmb: bool,
    /// LU0 block size shift (12: 4 KiB).
    pub block_shift: u8,
    /// LU0 blocks.
    pub lu0_blocks: u64,
    /// Device descriptor `wManufacturerID`.
    pub manufacturer_id: u16,
    /// Device descriptor `wSpecVersion`.
    pub spec_version: u16,
    /// `bQueueDepth`.
    pub queue_depth: u8,
    /// Manufacturer name string.
    pub manufacturer: &'static str,
    /// Product name string.
    pub product: &'static str,
    /// Serial number string.
    pub serial: &'static str,
    /// Report UNIT ATTENTION (POWER ON, RESET, OR BUS DEVICE RESET
    /// OCCURRED, 29h/00h) to the first command after each link startup
    /// other than INQUIRY, REQUEST SENSE and REPORT LUNS, as QEMU's
    /// device and real devices do.
    pub unit_attention: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            nutrs: 32,
            nutmrs: 8,
            version: 0x0310,
            mcq: false,
            mcq_queues: 4,
            lsdb_removed: false,
            s64: true,
            hce_latency: Duration::from_micros(200),
            uic_latency: Duration::from_micros(5),
            cmd_latency: Duration::from_micros(10),
            fdeviceinit_reads: 2,
            lanes: 2,
            max_hs_gear: 4,
            block_shift: 12,
            lu0_blocks: 256,
            lus: 1,
            features: Features::default(),
            max_blocks: 0,
            discard: Some(scsi::unmap::Limits {
                blocks: 65536,
                descriptors: 64,
                granularity: 1,
                alignment: Some(0),
            }),
            rpmb_units: [0; 4],
            rpmb_io_size: 0x40,
            advanced_rpmb: false,
            manufacturer_id: 0x0145,
            spec_version: 0x0310,
            queue_depth: 32,
            manufacturer: "PURESIM",
            product: "halos-ufs model",
            serial: "0123456789",
            unit_attention: false,
        }
    }
}

impl ModelConfig {
    /// A UFSHCI 4.0 controller with MCQ (the CQE has no task tag).
    #[must_use]
    pub fn mcq() -> Self {
        Self {
            mcq: true,
            version: 0x0400,
            ..Self::default()
        }
    }
}

/// An injected fault. Each applies to the next matching event and is
/// consumed (except the sticky ones noted).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The next transfer request is held by the device: no completion
    /// until it is aborted or cleared.
    Hold,
    /// Ignore transfer and task clears, and MCQ SQ stop. Sticky.
    ClearStuck,
    /// The next transfer request completes with this OCS and no response.
    Ocs(u8),
    /// The next SCSI command answers CHECK CONDITION with this sense key,
    /// ASC and ASCQ.
    CheckCondition(u8, u8, u8),
    /// Reject a matching query before applying it.
    RejectQuery {
        /// Query opcode.
        opcode: u8,
        /// Attribute, descriptor or flag ID.
        idn: u8,
        /// Query result code.
        response: u8,
    },
    /// Acknowledge the next write of this attribute without applying it.
    IgnoreAttributeWrite(u8),
    /// Transfer at most this many bytes for the next ordinary READ.
    ShortRead(u32),
    /// Apply the next write of this attribute but lose its completion.
    LoseAttributeAck(u8),
    /// Apply the next successful device START STOP UNIT but hold its completion.
    LosePowerAck,
    /// Alter the query response ID.
    BadQueryEcho,
    /// Truncate the next descriptor to this many bytes.
    ShortDescriptor(u8),
    /// The next query answers with this response code.
    QueryResponse(u8),
    /// The next `n` link startups fail with `DME_FAILURE`.
    LinkStartupFail(u32),
    /// `fDeviceInit` never clears (sticky).
    DeviceInitStuck,
    /// `HCE` never reads back 1 (sticky until cleared by `clear_faults`).
    HceStuck,
    /// The next `PA_PWRMODE` change reports `PWR_ERROR_CAP`.
    PwrModeFail,
    /// The next hibernate enter reports `PWR_FATAL_ERROR`.
    HibernFail,
    /// The next Hibern8 exit fails, leaving the link asleep.
    HibernExitFail,
}

/// Something the model executed, for test assertions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Executed {
    /// A NOP OUT.
    Nop {
        /// Task tag.
        tag: u8,
    },
    /// A query request.
    Query {
        /// Task tag.
        tag: u8,
        /// The query fields.
        query: Query,
    },
    /// A SCSI command.
    Scsi {
        /// Task tag.
        tag: u8,
        /// LUN.
        lun: u8,
        /// Opcode.
        opcode: u8,
        /// Which queue (`None`: legacy list).
        queue: Option<u8>,
    },
    /// A task management function.
    Task {
        /// Function.
        function: u8,
        /// Target tag.
        target: u8,
        /// Service response given.
        response: u8,
    },
    /// A UIC command.
    Uic {
        /// Opcode.
        opcode: u8,
        /// Argument 1.
        arg1: u32,
        /// Argument 3.
        arg3: u32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Work {
    HceReady,
    Uic,
    Transfer(u8),
    Task(u8),
    Sq(u8),
}

/// A request the device holds (fault [`Fault::Hold`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Held {
    /// Legacy slot, or `None` for MCQ.
    slot: Option<u8>,
    queue: Option<u8>,
    tag: u8,
    lun: u8,
    ucd: u64,
    aborted: bool,
}

#[derive(Debug, Clone, Default)]
struct McqQueue {
    sq_base: u64,
    cq_base: u64,
    sq_attr: u32,
    cq_attr: u32,
    sq_head: u32,
    sq_tail: u32,
    cq_head: u32,
    cq_tail: u32,
    sqrts: u32,
    sqrtc: u32,
    sqcti: u32,
    cqis: u32,
    cqie: u32,
    iacr: u32,
    daos: [u32; 4],
}

impl McqQueue {
    fn entries(attr: u32) -> u32 {
        ((attr & 0xffff) + 1) / mcq_cfg::MCQ_ENTRY_SIZE_IN_DWORD
    }
    fn enabled(attr: u32) -> bool {
        attr & mcq_cfg::QUEUE_EN != 0
    }
}

/// The model.
pub struct UfsModel {
    cfg: ModelConfig,
    exynos: Option<exynos::Dma>,
    ice: Option<qcom::IceDma>,
    presence: Presence,
    // ---- host controller registers ----
    is: u32,
    ie: u32,
    hcs: u32,
    hce: u32,
    uec: [u32; 5],
    utriacr: u32,
    utrlba: u64,
    utrldbr: u32,
    utrlrsr: u32,
    utmrlba: u64,
    utmrldbr: u32,
    utmrlrsr: u32,
    uiccmd: u32,
    uicarg: [u32; 3],
    ahit: u32,
    mem_cfg: u32,
    mcq_cfg_reg: u32,
    queues: Vec<McqQueue>,
    work: Vec<(Instant, Work)>,
    // ---- link / device ----
    link_up: bool,
    hibern8: bool,
    local_attrs: BTreeMap<u32, u32>,
    peer_attrs: BTreeMap<u32, u32>,
    flags: [bool; 32],
    attrs: [u32; 64],
    fdeviceinit_left: u32,
    /// The SCSI target behind the UFS device: LU0 and its SCSI behaviour.
    lu: ScsiModel,
    service: service::Services,
    timestamp: u64,
    rtc_seconds: u64,
    held: Vec<Held>,
    faults: VecDeque<Fault>,
    executed: Vec<Executed>,
    config_desc: Vec<u8>,
}

impl UfsModel {
    /// A model built from `cfg`, powered on, controller disabled.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut lu = ScsiModel::new(scsi_model::ModelConfig {
            luns: cfg.lus,
            blocks: cfg.lu0_blocks,
            block_len: 1 << cfg.block_shift,
            // The UFS device raises its unit attention at link startup
            // (`unit_attention`), not at power-on: no command can reach it
            // before the link is up.
            power_on_unit_attention: false,
            vendor: *b"PURESIM ",
            product: *b"UFS RAM DISK    ",
            revision: *b"0001",
            ..scsi_model::ModelConfig::default()
        });
        lu.set_unmap(cfg.discard);
        lu.set_max_blocks(cfg.max_blocks);
        let queues = vec![McqQueue::default(); usize::from(cfg.mcq_queues)];
        let mut m = Self {
            exynos: None,
            ice: None,
            presence: Presence::new(BAR_SIZE),
            is: 0,
            ie: 0,
            hcs: 0,
            hce: 0,
            uec: [0; 5],
            utriacr: 0,
            utrlba: 0,
            utrldbr: 0,
            utrlrsr: 0,
            utmrlba: 0,
            utmrldbr: 0,
            utmrlrsr: 0,
            uiccmd: 0,
            uicarg: [0; 3],
            ahit: 0,
            mem_cfg: 0,
            mcq_cfg_reg: 0,
            queues,
            work: Vec::new(),
            link_up: false,
            hibern8: false,
            local_attrs: BTreeMap::new(),
            peer_attrs: BTreeMap::new(),
            flags: [false; 32],
            attrs: [0; 64],
            fdeviceinit_left: 0,
            lu,
            service: service::Services::new(&cfg),
            timestamp: 0,
            rtc_seconds: 0,
            held: Vec::new(),
            faults: VecDeque::new(),
            executed: Vec::new(),
            config_desc: vec![0x90, desc_idn::CONFIGURATION],
            cfg,
        };
        m.sync_protection();
        m.reset_queue_daos();
        m.reset_unipro();
        if let Some(boot) = m.cfg.features.boot {
            m.attrs[usize::from(attr_idn::BOOT_LU_EN)] = u32::from(boot.selected);
        }
        m.attrs[usize::from(attr_idn::MAX_DATA_IN)] = 0x08;
        m.attrs[usize::from(attr_idn::MAX_DATA_OUT)] = 0x08;
        m.attrs[usize::from(attr_idn::MAX_NUM_OF_RTT)] = 2;
        m.attrs[usize::from(attr_idn::REF_CLK_FREQ)] = desc::ref_clk::MHZ_19_2;
        m.attrs[usize::from(attr_idn::POWER_MODE)] = 0x11;
        if let Some(buffer) = m.cfg.features.booster {
            m.attrs[0x1d] = 10;
            m.attrs[0x1f] = buffer.units;
        }
        m
    }

    fn reset_queue_daos(&mut self) {
        for (i, q) in self.queues.iter_mut().enumerate() {
            let b = (OPR_BASE + OPR_STRIDE * i) as u32;
            q.daos = [
                b,
                b + off::SQIS as u32,
                b + off::CQD as u32,
                b + off::CQIS as u32,
            ];
        }
    }

    fn reset_unipro(&mut self) {
        let lanes = self.cfg.lanes;
        let mut t = BTreeMap::new();
        t.insert(uic::mib(attr::PA_AVAILTXDATALANES), lanes);
        t.insert(uic::mib(attr::PA_AVAILRXDATALANES), lanes);
        t.insert(uic::mib(attr::PA_CONNECTEDTXDATALANES), lanes);
        t.insert(uic::mib(attr::PA_CONNECTEDRXDATALANES), lanes);
        t.insert(uic::mib(attr::PA_ACTIVETXDATALANES), 1);
        t.insert(uic::mib(attr::PA_ACTIVERXDATALANES), 1);
        t.insert(uic::mib(attr::PA_MAXRXHSGEAR), self.cfg.max_hs_gear);
        t.insert(uic::mib(attr::PA_MAXRXPWMGEAR), 4);
        t.insert(uic::mib(attr::PA_TXGEAR), 1);
        t.insert(uic::mib(attr::PA_RXGEAR), 1);
        t.insert(
            uic::mib(attr::PA_PWRMODE),
            pwr_mode::encode(pwr_mode::SLOWAUTO_MODE, pwr_mode::SLOWAUTO_MODE),
        );
        t.insert(uic::mib(attr::PA_LOCAL_TX_LCC_ENABLE), 0);
        t.insert(uic::mib(attr::PA_GRANULARITY), 3);
        t.insert(uic::mib(attr::PA_TACTIVATE), 1);
        t.insert(uic::mib(attr::PA_HIBERN8TIME), 1);
        self.peer_attrs = t.clone();
        self.local_attrs = t;
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// LU0's contents.
    #[must_use]
    pub fn lu0(&self) -> &[u8] {
        self.lu.store(0)
    }
    /// LU0's contents, mutably.
    pub fn lu0_mut(&mut self) -> &mut [u8] {
        self.lu.store_mut(0)
    }
    /// Everything executed so far.
    #[must_use]
    pub fn executed(&self) -> &[Executed] {
        &self.executed
    }
    /// Forget the execution log.
    pub fn clear_executed(&mut self) {
        self.executed.clear();
    }
    /// Is the link up?
    #[must_use]
    pub fn link_up(&self) -> bool {
        self.link_up
    }
    /// Is the link in hibernate?
    #[must_use]
    pub fn hibern8(&self) -> bool {
        self.hibern8
    }
    /// A device flag.
    #[must_use]
    pub fn flag(&self, idn: u8) -> bool {
        self.flags[usize::from(idn) % 32]
    }
    /// A device attribute.
    #[must_use]
    pub fn attr(&self, idn: u8) -> u32 {
        self.attrs[usize::from(idn) % 64]
    }
    /// A local UniPro attribute.
    #[must_use]
    pub fn unipro(&self, attr: u16) -> Option<u32> {
        self.local_attrs.get(&uic::mib(attr)).copied()
    }
    /// Requests the device is holding.
    #[must_use]
    pub fn held(&self) -> usize {
        self.held.len()
    }
    /// Is MCQ mode selected?
    #[must_use]
    pub fn mcq_mode(&self) -> bool {
        self.mem_cfg & regs::MCQ_MODE_SELECT != 0
    }
    /// `REG_UFS_MCQ_CFG`.
    #[must_use]
    pub fn mcq_cfg(&self) -> u32 {
        self.mcq_cfg_reg
    }
    /// Is hardware queue `i` enabled (SQ and CQ)?
    #[must_use]
    pub fn queue_enabled(&self, i: usize) -> bool {
        self.queues
            .get(i)
            .is_some_and(|q| McqQueue::enabled(q.sq_attr) && McqQueue::enabled(q.cq_attr))
    }

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push_back(f);
    }
    /// Drop every pending fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    /// Raise a UIC error: set the five error code registers and `IS.UE`.
    pub fn raise_uic_error(&mut self, pa: u32, dl: u32, nl: u32, tl: u32, dme: u32) {
        self.uec = [pa, dl, nl, tl, dme];
        self.is |= regs::UIC_ERROR;
    }
    /// Raise `IS` error bits (e.g. `CONTROLLER_FATAL_ERROR`).
    pub fn raise(&mut self, is: u32) {
        self.is |= is;
        if is & regs::UIC_LINK_LOST != 0 {
            self.link_up = false;
        }
    }
    /// The device leaves the bus: every register reads all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    fn take_fault(&mut self, pred: impl Fn(&Fault) -> bool) -> Option<Fault> {
        let i = self.faults.iter().position(pred)?;
        self.faults.remove(i)
    }
    fn has_fault(&self, pred: impl Fn(&Fault) -> bool) -> bool {
        self.faults.iter().any(pred)
    }

    fn schedule(&mut self, cx: &mut Ctx, after: Duration, w: Work) {
        // A command can preempt an already armed auto-Hibern8 timer.
        let at = cx.now() + after;
        self.work.push((at, w));
        cx.wake_at(at);
    }

    fn cap(&self) -> u32 {
        let mut c = u32::from(self.cfg.nutrs - 1)
            | (1 << 8)
            | (u32::from(self.cfg.nutmrs - 1) << 16)
            | (1 << 23);
        if self.cfg.s64 {
            c |= 1 << 24;
        }
        if self.cfg.lsdb_removed {
            c |= 1 << 29;
        }
        if self.cfg.mcq {
            c |= 1 << 30;
        }
        c
    }

    fn mcqcap(&self) -> u32 {
        if !self.cfg.mcq {
            return 0;
        }
        u32::from(self.cfg.mcq_queues - 1) | (1 << 8) | (QCFGPTR << 16)
    }

    /// Controller reset (`HCE` 1 → 0): every list and queue stops, the
    /// link goes down. The device keeps its contents and flags.
    fn host_reset(&mut self) {
        self.is = 0;
        self.ie = 0;
        self.hcs = 0;
        self.utrldbr = 0;
        self.utmrldbr = 0;
        self.utrlrsr = 0;
        self.utmrlrsr = 0;
        self.utriacr = 0;
        self.mem_cfg = 0;
        self.link_up = false;
        self.hibern8 = false;
        self.ahit = 0;
        self.work.retain(|(_, w)| matches!(w, Work::HceReady));
        self.held.clear();
        for q in &mut self.queues {
            let daos = q.daos;
            *q = McqQueue::default();
            q.daos = daos;
        }
        self.reset_unipro();
    }

    // -----------------------------------------------------------------
    // UIC
    // -----------------------------------------------------------------

    fn run_uic(&mut self) {
        let op = (self.uiccmd & 0xff) as u8;
        let arg1 = self.uicarg[0];
        let arg3 = self.uicarg[2];
        self.executed.push(Executed::Uic {
            opcode: op,
            arg1,
            arg3,
        });
        let mut result = uic::result::SUCCESS;
        let mut value = arg3;
        let mut pwr: Option<u32> = None;
        match op {
            uic_op::DME_LINK_STARTUP => {
                if let Some(Fault::LinkStartupFail(n)) =
                    self.take_fault(|f| matches!(f, Fault::LinkStartupFail(_)))
                {
                    if n > 1 {
                        self.faults.push_front(Fault::LinkStartupFail(n - 1));
                    }
                    result = uic::result::DME_FAILURE;
                } else {
                    self.link_up = true;
                    self.hcs |= 0x1 | 0x2 | 0x4;
                    self.is |= regs::UIC_LINK_STARTUP;
                    // A LINERESET happens during link startup.
                    self.uec[0] = 0x8000_0010;
                    // The device needs fDeviceInit again.
                    self.flags[usize::from(flag_idn::FDEVICEINIT)] = false;
                    self.service.reset(self.cfg.unit_attention);
                    self.attrs[usize::from(attr_idn::POWER_MODE)] = 0x11;
                    if self.cfg.unit_attention {
                        self.lu.reset();
                    }
                }
            }
            uic_op::DME_GET | uic_op::DME_PEER_GET => {
                let peer = op == uic_op::DME_PEER_GET;
                if peer && !self.link_up {
                    result = uic::result::PEER_COMM_FAILURE;
                } else {
                    let t = if peer {
                        &self.peer_attrs
                    } else {
                        &self.local_attrs
                    };
                    match t.get(&arg1) {
                        Some(v) => value = *v,
                        None => result = uic::result::INVALID_ATTR,
                    }
                }
            }
            uic_op::DME_SET | uic_op::DME_PEER_SET => {
                let peer = op == uic_op::DME_PEER_SET;
                if peer && !self.link_up {
                    result = uic::result::PEER_COMM_FAILURE;
                } else if peer {
                    self.peer_attrs.insert(arg1, arg3);
                } else {
                    self.local_attrs.insert(arg1, arg3);
                    if uic::attr_id(arg1) == attr::PA_PWRMODE {
                        if self.take_fault(|f| *f == Fault::PwrModeFail).is_some() {
                            pwr = Some(upmcrs::PWR_ERROR_CAP);
                        } else {
                            pwr = Some(upmcrs::PWR_LOCAL);
                        }
                        self.is |= regs::UIC_POWER_MODE;
                    }
                }
            }
            uic_op::DME_HIBER_ENTER => {
                if self.take_fault(|f| *f == Fault::HibernFail).is_some() {
                    pwr = Some(upmcrs::PWR_FATAL_ERROR);
                } else {
                    self.hibern8 = true;
                    pwr = Some(upmcrs::PWR_LOCAL);
                }
                self.is |= regs::UIC_HIBERNATE_ENTER;
            }
            uic_op::DME_HIBER_EXIT => {
                if self.take_fault(|f| *f == Fault::HibernExitFail).is_some() {
                    pwr = Some(upmcrs::PWR_FATAL_ERROR);
                } else {
                    self.hibern8 = false;
                    pwr = Some(upmcrs::PWR_LOCAL);
                }
                self.is |= regs::UIC_HIBERNATE_EXIT;
            }
            uic_op::DME_RESET | uic_op::DME_ENABLE | uic_op::DME_END_PT_RST => {}
            _ => result = uic::result::INVALID_ATTR,
        }
        if let Some(p) = pwr {
            self.hcs = (self.hcs & !(0x7 << 8)) | (p << 8);
        }
        self.uicarg[1] = (self.uicarg[1] & !0xff) | u32::from(result);
        self.uicarg[2] = value;
        self.is |= regs::UIC_COMMAND_COMPL;
        self.hcs |= 0x8;
    }

    // -----------------------------------------------------------------
    // Transfer requests (shared by the legacy list and MCQ)
    // -----------------------------------------------------------------

    /// Execute the request `utrd` describes. `None`: the device holds it.
    fn execute(
        &mut self,
        bus: &mut Bus,
        utrd: &Utrd,
        slot: Option<u8>,
        queue: Option<u8>,
    ) -> Option<u8> {
        let ucd = utrd.ucd_base & !0x7f;
        let mut cmd = [0u8; upiu::GENERAL_UPIU_REQUEST_SIZE];
        bus.read(BusAddr(ucd), &mut cmd);
        let h = Header::decode(cmd[..12].try_into().unwrap());
        let held = Held {
            slot,
            queue,
            tag: h.task_tag,
            lun: h.lun,
            ucd,
            aborted: false,
        };
        if self.take_fault(|f| *f == Fault::Hold).is_some() {
            self.held.push(held);
            return None;
        }
        if let Some(Fault::Ocs(o)) = self.take_fault(|f| matches!(f, Fault::Ocs(_))) {
            return Some(o);
        }
        if let Some(ice) = &mut self.ice {
            if !ice.valid(utrd, h.transaction_code) {
                return Some(ocs::INVALID_CRYPTO_CONFIG);
            }
        } else if utrd.header.enable_crypto {
            return Some(ocs::INVALID_CRYPTO_CONFIG);
        }
        let (rsp_addr, rsp_len, prdt) = if let Some(engine) = &mut self.exynos {
            match engine.parse(bus, utrd, &h, slot) {
                Ok(data) => data,
                Err(code) => return Some(code),
            }
        } else {
            let rsp_addr = ucd + u64::from(utrd.response_upiu_offset) * 4;
            let rsp_len = usize::from(utrd.response_upiu_length) * 4;
            let prdt_addr = ucd + u64::from(utrd.prd_table_offset) * 4;
            let prdt: Vec<(u64, u32)> = (0..u64::from(utrd.prd_table_length))
                .map(|i| {
                    let mut e = [0u8; PRDT_ENTRY_SIZE];
                    bus.read(BusAddr(prdt_addr + i * PRDT_ENTRY_SIZE as u64), &mut e);
                    let (a, l) = ufs::wire::utrd::read_prdt_entry(&e[..], 0);
                    (a.0, l)
                })
                .collect();

            (rsp_addr, rsp_len, prdt)
        };
        let mut rsp: Vec<u8> = match h.transaction_code {
            trans::NOP_OUT => {
                self.executed.push(Executed::Nop { tag: h.task_tag });
                Header {
                    transaction_code: trans::NOP_IN,
                    task_tag: h.task_tag,
                    ..Header::default()
                }
                .encode()
                .to_vec()
            }
            trans::QUERY_REQ => {
                let q = Query::read(&cmd[..], 0);
                let mut data = vec![0u8; usize::from(h.data_segment_length)];
                if !data.is_empty() {
                    bus.read(
                        BusAddr(ucd + upiu::GENERAL_UPIU_REQUEST_SIZE as u64),
                        &mut data,
                    );
                }
                self.executed.push(Executed::Query {
                    tag: h.task_tag,
                    query: q,
                });
                let osf3 = u64::from_be_bytes(cmd[16..24].try_into().unwrap());
                let rsp = self.query(&h, &q, &data, osf3);
                if q.opcode == query_opcode::WRITE_ATTR
                    && self
                        .take_fault(|f| *f == Fault::LoseAttributeAck(q.idn))
                        .is_some()
                {
                    self.held.push(held);
                    return None;
                }
                rsp
            }
            trans::COMMAND => {
                let cdb = upiu::command_cdb(&cmd[..], 0);
                self.executed.push(Executed::Scsi {
                    tag: h.task_tag,
                    lun: h.lun,
                    opcode: cdb[0],
                    queue,
                });
                let exp = upiu::command_exp_len(&cmd[..], 0);
                let rsp = self.scsi(bus, &h, &cdb, exp, &prdt);
                if h.lun == upiu::wlun::UFS_DEVICE
                    && cdb[0] == scsi::cdb::opcode::START_STOP
                    && Header::decode(rsp[..12].try_into().unwrap()).status == 0
                    && self.take_fault(|f| *f == Fault::LosePowerAck).is_some()
                {
                    self.held.push(held);
                    return None;
                }
                rsp
            }
            _ => Header {
                transaction_code: trans::REJECT_UPIU,
                task_tag: h.task_tag,
                ..Header::default()
            }
            .encode()
            .to_vec(),
        };
        if h.transaction_code == trans::COMMAND && self.attrs[0x0d] & self.attrs[0x0e] != 0 {
            rsp[9] |= 1;
        }
        if rsp.len() > rsp_len {
            return Some(ocs::MISMATCH_RESP_UPIU_SIZE);
        }
        bus.write(BusAddr(rsp_addr), &rsp);
        Some(ocs::SUCCESS)
    }

    fn query(&mut self, h: &Header, q: &Query, data: &[u8], osf3: u64) -> Vec<u8> {
        let mut result = query_result::SUCCESS;
        let mut rq = *q;
        let mut payload: Vec<u8> = Vec::new();
        if let Some(Fault::QueryResponse(r)) =
            self.take_fault(|f| matches!(f, Fault::QueryResponse(_)))
        {
            result = r;
        } else if let Some(Fault::RejectQuery { response, .. }) = self.take_fault(
            |f| matches!(f,Fault::RejectQuery{opcode,idn,..} if *opcode==q.opcode && *idn==q.idn),
        ) {
            result = response;
        } else if let Some(code) = self.query_check(q) {
            result = code;
        } else {
            match q.opcode {
                query_opcode::READ_DESC => match self.descriptor(q.idn, q.index) {
                    Some(d) => {
                        let mut n = d.len().min(usize::from(q.length));
                        if let Some(Fault::ShortDescriptor(length)) =
                            self.take_fault(|f| matches!(f, Fault::ShortDescriptor(_)))
                        {
                            n = n.min(usize::from(length));
                        }
                        payload = d[..n].to_vec();
                        rq.length = n as u16;
                    }
                    None => result = query_result::INVALID_IDN,
                },
                query_opcode::WRITE_DESC => {
                    if q.idn == desc_idn::CONFIGURATION {
                        self.config_desc = data.to_vec();
                    } else {
                        result = query_result::NOT_WRITEABLE;
                    }
                }
                query_opcode::READ_ATTR | query_opcode::WRITE_ATTR => {
                    if usize::from(q.idn) >= self.attrs.len() {
                        result = query_result::INVALID_IDN;
                    } else if q.opcode == query_opcode::WRITE_ATTR {
                        if self
                            .take_fault(|f| *f == Fault::IgnoreAttributeWrite(q.idn))
                            .is_none()
                        {
                            self.apply_attribute(q, osf3);
                        }
                    } else {
                        rq.value = self.attrs[usize::from(q.idn)];
                    }
                }
                query_opcode::READ_FLAG
                | query_opcode::SET_FLAG
                | query_opcode::CLEAR_FLAG
                | query_opcode::TOGGLE_FLAG => {
                    let i = usize::from(q.idn);
                    if i >= self.flags.len() || i == 0 {
                        result = query_result::INVALID_IDN;
                    } else {
                        match q.opcode {
                            query_opcode::SET_FLAG => {
                                self.flags[i] = true;
                                if q.idn == flag_idn::FDEVICEINIT {
                                    self.fdeviceinit_left = self.cfg.fdeviceinit_reads;
                                }
                            }
                            query_opcode::CLEAR_FLAG => self.flags[i] = false,
                            query_opcode::TOGGLE_FLAG => self.flags[i] = !self.flags[i],
                            _ => {
                                if q.idn == flag_idn::FDEVICEINIT && self.flags[i] {
                                    let stuck = self.has_fault(|f| *f == Fault::DeviceInitStuck);
                                    if self.fdeviceinit_left == 0 && !stuck {
                                        self.flags[i] = false;
                                    } else {
                                        self.fdeviceinit_left =
                                            self.fdeviceinit_left.saturating_sub(1);
                                    }
                                }
                            }
                        }
                        if q.idn == flag_idn::PWR_ON_WPE && q.opcode != query_opcode::READ_FLAG {
                            self.sync_protection();
                        }
                        rq.value = u32::from(self.flags[i]);
                    }
                }
                _ => result = query_result::INVALID_OPCODE,
            }
        }
        if result != query_result::SUCCESS {
            payload.clear();
        }
        let rh = Header {
            transaction_code: trans::QUERY_RSP,
            task_tag: h.task_tag,
            function: h.function,
            response: result,
            data_segment_length: payload.len() as u16,
            ..Header::default()
        };
        let mut b = rh.encode().to_vec();
        b.extend_from_slice(&rq.encode_fields());
        if q.idn == attr_idn::TIMESTAMP
            && matches!(q.opcode, query_opcode::READ_ATTR | query_opcode::WRITE_ATTR)
        {
            b[16..24].copy_from_slice(&self.timestamp.to_be_bytes());
        }
        if self.take_fault(|f| *f == Fault::BadQueryEcho).is_some() {
            b[13] ^= 1;
        }
        b.extend_from_slice(&payload);
        b
    }

    fn descriptor(&self, idn: u8, index: u8) -> Option<Vec<u8>> {
        let c = &self.cfg;
        match idn {
            desc_idn::DEVICE => Some(
                desc::encode_device(
                    &DeviceDesc {
                        num_lu: c.lus,
                        num_wlu: 4,
                        spec_version: c.spec_version,
                        manufacturer_name: 1,
                        product_name: 2,
                        serial_number: 3,
                        oem_id: 4,
                        manufacturer_id: c.manufacturer_id,
                        queue_depth: c.queue_depth,
                        rtt_cap: 2,
                        product_revision: 5,
                        ..c.features.describe()
                    },
                    0x59,
                )[..0x59]
                    .to_vec(),
            ),
            desc_idn::GEOMETRY => Some(
                desc::encode_geometry(&GeometryDesc {
                    raw_capacity: ((c.lu0_blocks << c.block_shift) >> 9) * u64::from(c.lus),
                    max_num_lun: u8::from(c.lus > 8),
                    segment_size: 1024,
                    alloc_unit_size: 1,
                    min_block_size: 8,
                    rpmb_rw_size: c.rpmb_io_size,
                })
                .to_vec(),
            ),
            desc_idn::UNIT if index == upiu::wlun::RPMB => Some(self.rpmb_unit()),
            desc_idn::UNIT => Some(
                desc::encode_unit(&if index < c.lus {
                    UnitDesc {
                        unit_index: index,
                        lu_enable: 1,
                        boot_lun_id: c
                            .features
                            .boot
                            .and_then(|b| b.ids.get(usize::from(index)).copied())
                            .unwrap_or(0),
                        lu_write_protect: c
                            .features
                            .write_protect
                            .get(usize::from(index))
                            .copied()
                            .unwrap_or(0),
                        lu_queue_depth: c.queue_depth,
                        logical_block_size: c.block_shift,
                        logical_block_count: c.lu0_blocks,
                        provisioning_type: if c.discard.is_some() { 2 } else { 0 },
                        wb_alloc_units: c
                            .features
                            .booster
                            .filter(|b| b.lun == Some(index))
                            .map_or(0, |b| b.units),
                        ..UnitDesc::default()
                    }
                } else {
                    UnitDesc {
                        unit_index: index,
                        ..UnitDesc::default()
                    }
                })
                .to_vec(),
            ),
            desc_idn::STRING => {
                let s = match index {
                    1 => c.manufacturer,
                    2 => c.product,
                    3 => c.serial,
                    4 => "OEM",
                    5 => "0001",
                    _ => return None,
                };
                let d = desc::encode_string(s.as_bytes());
                Some(d[..usize::from(d[0])].to_vec())
            }
            desc_idn::INTERCONNECT => Some(vec![6, desc_idn::INTERCONNECT, 0x01, 0x80, 0x04, 0x10]),
            desc_idn::CONFIGURATION => Some(self.config_desc.clone()),
            desc_idn::POWER => Some(c.features.device_power()),
            desc_idn::HEALTH => Some(c.features.device_health()),
            _ => None,
        }
    }

    /// A RESPONSE UPIU with `status` and (for CHECK CONDITION) its
    /// autosense: the sense data segment is the 2-byte length and the
    /// sense bytes.
    fn status_response(h: &Header, status: u8, resid: u32, sense: &[u8]) -> Vec<u8> {
        let n = sense.len().min(upiu::SENSE_SIZE);
        let rh = Header {
            transaction_code: trans::RESPONSE,
            flags: if resid != 0 {
                upiu::flags::UNDERFLOW
            } else {
                0
            },
            lun: h.lun,
            task_tag: h.task_tag,
            status,
            data_segment_length: if n == 0 { 0 } else { (n + 2) as u16 },
            ..Header::default()
        };
        upiu::response(&rh, resid, &sense[..n]).to_vec()
    }

    fn check_condition(h: &Header, key: SenseKey, asc: u8, ascq: u8) -> Vec<u8> {
        Self::status_response(
            h,
            Status::CheckCondition.raw(),
            0,
            &fixed_sense(key, asc, ascq),
        )
    }

    /// A COMMAND UPIU: the UFS framing around [`ScsiModel::execute`]
    /// (JESD220 10.7.1): data-out gathered from the PRDT, data-in
    /// scattered into it up to the expected length, the residual and the
    /// autosense in the response.
    fn scsi(
        &mut self,
        bus: &mut Bus,
        h: &Header,
        cdb16: &[u8; 16],
        exp: u32,
        prdt: &[(u64, u32)],
    ) -> Vec<u8> {
        if let Some(Fault::CheckCondition(k, a, q)) =
            self.take_fault(|f| matches!(f, Fault::CheckCondition(..)))
        {
            return Self::check_condition(h, SenseKey::from_raw(k), a, q);
        }
        if h.lun == upiu::wlun::UFS_DEVICE {
            return self.power(h, cdb16, exp);
        }
        if self.service.sleeping() {
            return Self::check_condition(h, SenseKey::NotReady, 0x04, 0x02);
        }
        if h.lun == upiu::wlun::RPMB {
            return self.security(bus, h, cdb16, exp, prdt);
        }
        let len = match cdb16[0] >> 5 {
            0 => 6,
            1 | 2 => 10,
            5 => 12,
            _ => 16,
        };
        let cdb = &cdb16[..len];
        let out_len = self.lu.data_out_len(cdb);
        let data_out = if out_len > 0 {
            gather(bus, prdt, out_len)
        } else {
            Vec::new()
        };
        let r = self
            .lu
            .execute(u64::from(h.lun), cdb, &data_out)
            .expect("the SCSI target never vanishes on its own: UfsModel::vanish takes the bus");
        if r.status != Status::Good {
            return Self::status_response(h, r.status.raw(), 0, &r.sense);
        }
        let moved = if out_len > 0 {
            data_out.len()
        } else {
            let mut n = r.data.len().min(exp as usize);
            if matches!(cdb16[0], scsi::opcode::READ_10 | scsi::opcode::READ_16)
                && let Some(Fault::ShortRead(bytes)) =
                    self.take_fault(|f| matches!(f, Fault::ShortRead(_)))
            {
                n = n.min(bytes as usize);
            }
            scatter(bus, prdt, &r.data[..n])
        };
        Self::good(h, exp.saturating_sub(moved as u32))
    }

    fn good(h: &Header, resid: u32) -> Vec<u8> {
        let rh = Header {
            transaction_code: trans::RESPONSE,
            flags: if resid != 0 {
                upiu::flags::UNDERFLOW
            } else {
                0
            },
            lun: h.lun,
            task_tag: h.task_tag,
            ..Header::default()
        };
        upiu::response(&rh, resid, &[]).to_vec()
    }

    fn run_transfer(&mut self, bus: &mut Bus, slot: u8) {
        let bit = 1u32 << slot;
        if self.utrldbr & bit == 0 || self.utrlrsr & 1 == 0 || !self.link_up {
            return;
        }
        let at = self.utrlba + u64::from(slot) * UTRD_SIZE as u64;
        let mut b = [0u8; UTRD_SIZE];
        bus.read(BusAddr(at), &mut b);
        let utrd = Utrd::decode(&b);
        if let Some(o) = self.execute(bus, &utrd, Some(slot), None) {
            bus.write(BusAddr(at + 8), &[o]);
            self.utrldbr &= !bit;
            self.is |= regs::UTP_TRANSFER_REQ_COMPL;
        }
    }

    fn run_task(&mut self, bus: &mut Bus, slot: u8) {
        let bit = 1u32 << slot;
        if self.utmrldbr & bit == 0 || self.utmrlrsr & 1 == 0 {
            return;
        }
        let at = self.utmrlba + u64::from(slot) * UTMRD_SIZE as u64;
        let mut b = [0u8; UTMRD_SIZE];
        bus.read(BusAddr(at), &mut b);
        let req = TaskRequest::read(&b[..], UTMRD_REQ_OFFSET);
        if let Some(engine) = &self.exynos
            && !engine.task_valid(slot, req.function)
        {
            bus.write(BusAddr(at + 8), &[ocs::INVALID_CMD_TABLE_ATTR]);
            self.utmrldbr &= !bit;
            self.is |= regs::UTP_TASK_REQ_COMPL;
            return;
        }
        let target = req.target_tag as u8;
        let response = match req.function {
            tm_function::QUERY_TASK => {
                if self
                    .held
                    .iter()
                    .any(|x| x.tag == target && x.lun == req.lun && !x.aborted)
                {
                    tm_response::SUCCEEDED
                } else {
                    tm_response::COMPL
                }
            }
            tm_function::ABORT_TASK => {
                for x in &mut self.held {
                    if x.tag == target && x.lun == req.lun {
                        x.aborted = true;
                    }
                }
                tm_response::COMPL
            }
            tm_function::LOGICAL_RESET
            | tm_function::ABORT_TASK_SET
            | tm_function::CLEAR_TASK_SET => {
                for x in &mut self.held {
                    if x.lun == req.lun {
                        x.aborted = true;
                    }
                }
                tm_response::COMPL
            }
            tm_function::QUERY_TASK_SET => {
                if self.held.iter().any(|x| x.lun == req.lun && !x.aborted) {
                    tm_response::SUCCEEDED
                } else {
                    tm_response::COMPL
                }
            }
            _ => tm_response::NOT_SUPPORTED,
        };
        self.executed.push(Executed::Task {
            function: req.function,
            target,
            response,
        });
        let rsp = TaskResponse {
            header: Header {
                transaction_code: trans::TASK_RSP,
                lun: req.lun,
                task_tag: req.task_tag,
                ..Header::default()
            },
            output1: u32::from(response),
            output2: 0,
        };
        bus.write(BusAddr(at + UTMRD_RSP_OFFSET as u64), &rsp.encode());
        bus.write(BusAddr(at + 8), &[ocs::SUCCESS]);
        self.utmrldbr &= !bit;
        self.is |= regs::UTP_TASK_REQ_COMPL;
    }

    // -----------------------------------------------------------------
    // MCQ
    // -----------------------------------------------------------------

    fn run_sq(&mut self, bus: &mut Bus, qi: u8) {
        if !self.mcq_mode() || !self.link_up {
            return;
        }
        let idx = usize::from(qi);
        loop {
            let q = &self.queues[idx];
            if !McqQueue::enabled(q.sq_attr)
                || q.sqrts & mcq_opr::SQ_STS != 0
                || q.sq_head == q.sq_tail
            {
                return;
            }
            let n = McqQueue::entries(q.sq_attr);
            let at = q.sq_base + u64::from(q.sq_head) * UTRD_SIZE as u64;
            self.queues[idx].sq_head = (q.sq_head + 1) % n;
            let mut b = [0u8; UTRD_SIZE];
            bus.read(BusAddr(at), &mut b);
            let utrd = Utrd::decode(&b);
            if utrd.header.command_type == UTP_CMD_TYPE_NULLIFIED {
                continue;
            }
            if let Some(o) = self.execute(bus, &utrd, None, Some(qi)) {
                let mut cmd = [0u8; 12];
                bus.read(BusAddr(utrd.ucd_base & !0x7f), &mut cmd);
                let h = Header::decode(&cmd);
                self.post_cqe(bus, qi, &utrd, o, h.task_tag, h.lun);
            }
        }
    }

    fn post_cqe(&mut self, bus: &mut Bus, qi: u8, utrd: &Utrd, o: u8, tag: u8, lun: u8) {
        let i = usize::from(qi);
        let tag_in_cqe = self.cfg.version >= 0x410;
        let q = &mut self.queues[i];
        if !McqQueue::enabled(q.cq_attr) {
            return;
        }
        let n = McqQueue::entries(q.cq_attr);
        let cqe = CqEntry {
            command_desc_base_addr: (utrd.ucd_base & !0x7f) | u64::from(qi & 0x1f),
            response_upiu_length: utrd.response_upiu_length,
            response_upiu_offset: utrd.response_upiu_offset,
            prd_table_length: utrd.prd_table_length,
            prd_table_offset: utrd.prd_table_offset,
            overall_status: o,
            task_tag: if tag_in_cqe { tag } else { 0 },
            lun,
            ..CqEntry::default()
        };
        bus.write(
            BusAddr(q.cq_base + u64::from(q.cq_tail) * CQE_SIZE as u64),
            &cqe.encode(),
        );
        q.cq_tail = (q.cq_tail + 1) % n;
        q.cqis |= mcq_opr::CQIS_TAIL_ENT_PUSH_STS;
        self.is |= regs::MCQ_CQ_EVENT_STATUS;
    }

    fn sq_cleanup(&mut self, bus: &mut Bus, qi: u8) {
        let i = usize::from(qi);
        let nexus = self.queues[i].sqcti;
        let tag = (nexus & 0xff) as u8;
        let mut rtc = 0xF; // "no command found"
        if let Some(p) = self
            .held
            .iter()
            .position(|x| x.queue == Some(qi) && x.tag == tag)
        {
            let x = self.held.remove(p);
            let utrd = Utrd {
                ucd_base: x.ucd,
                response_upiu_length: 128,
                response_upiu_offset: 128,
                prd_table_offset: 256,
                ..Utrd::default()
            };
            self.post_cqe(bus, qi, &utrd, ocs::ABORTED, x.tag, x.lun);
            rtc = 0;
        }
        let q = &mut self.queues[i];
        q.sqrts = (q.sqrts & !mcq_opr::SQ_ICU_ERR_CODE_MASK) | mcq_opr::SQ_CUS | (rtc << 4);
    }

    fn mcq_cfg_write(&mut self, off: usize, v: u32) {
        let rel = off - QCFGPTR as usize * 0x200;
        let i = rel / regs::MCQ_QCFG_SIZE;
        let Some(q) = self.queues.get_mut(i) else {
            return;
        };
        match rel % regs::MCQ_QCFG_SIZE {
            off::SQATTR => {
                q.sq_attr = v;
                q.sq_head = 0;
                q.sq_tail = 0;
                q.sqrts = 0;
            }
            off::SQLBA => q.sq_base = (q.sq_base & !0xffff_ffff) | u64::from(v),
            off::SQUBA => q.sq_base = (q.sq_base & 0xffff_ffff) | (u64::from(v) << 32),
            off::SQDAO => q.daos[0] = v,
            off::SQISAO => q.daos[1] = v,
            off::CQATTR => {
                q.cq_attr = v;
                q.cq_head = 0;
                q.cq_tail = 0;
            }
            off::CQLBA => q.cq_base = (q.cq_base & !0xffff_ffff) | u64::from(v),
            off::CQUBA => q.cq_base = (q.cq_base & 0xffff_ffff) | (u64::from(v) << 32),
            off::CQDAO => q.daos[2] = v,
            off::CQISAO => q.daos[3] = v,
            _ => {}
        }
    }

    fn mcq_cfg_read(&self, off: usize) -> u32 {
        let rel = off - QCFGPTR as usize * 0x200;
        let i = rel / regs::MCQ_QCFG_SIZE;
        let Some(q) = self.queues.get(i) else {
            return 0;
        };
        match rel % regs::MCQ_QCFG_SIZE {
            off::SQATTR => q.sq_attr,
            off::SQLBA => q.sq_base as u32,
            off::SQUBA => (q.sq_base >> 32) as u32,
            off::SQDAO => q.daos[0],
            off::SQISAO => q.daos[1],
            off::CQATTR => q.cq_attr,
            off::CQLBA => q.cq_base as u32,
            off::CQUBA => (q.cq_base >> 32) as u32,
            off::CQDAO => q.daos[2],
            off::CQISAO => q.daos[3],
            _ => 0,
        }
    }

    fn opr_write(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let rel = off - OPR_BASE;
        let qi = rel / OPR_STRIDE;
        if rel % OPR_STRIDE == off::SQRTC
            && v & 3 == mcq_opr::SQ_STOP
            && self.has_fault(|f| *f == Fault::ClearStuck)
        {
            return;
        }
        let Some(q) = self.queues.get_mut(qi) else {
            return;
        };
        match rel % OPR_STRIDE {
            off::SQTP => {
                q.sq_tail = v / UTRD_SIZE as u32;
                let lat = self.cfg.cmd_latency;
                self.schedule(cx, lat, Work::Sq(qi as u8));
            }
            off::SQRTC => {
                q.sqrtc = v;
                if v & mcq_opr::SQ_ICU != 0 {
                    self.sq_cleanup(cx, qi as u8);
                } else if v & 0x3 == mcq_opr::SQ_STOP {
                    q.sqrts = (q.sqrts | mcq_opr::SQ_STS) & !mcq_opr::SQ_CUS;
                } else if v & 0x3 == mcq_opr::SQ_START {
                    q.sqrts &= !(mcq_opr::SQ_STS | mcq_opr::SQ_CUS);
                    let lat = self.cfg.cmd_latency;
                    self.schedule(cx, lat, Work::Sq(qi as u8));
                }
            }
            off::SQCTI => q.sqcti = v,
            off::CQHP => q.cq_head = v / CQE_SIZE as u32,
            off::CQISR => {
                q.cqis &= !v;
                if self.queues.iter().all(|q| q.cqis == 0) {
                    self.is &= !regs::MCQ_CQ_EVENT_STATUS;
                }
            }
            off::CQIE => q.cqie = v,
            off::MCQIACR => q.iacr = v,
            _ => {}
        }
    }

    fn opr_read(&self, off: usize) -> u32 {
        let rel = off - OPR_BASE;
        let Some(q) = self.queues.get(rel / OPR_STRIDE) else {
            return 0;
        };
        match rel % OPR_STRIDE {
            off::SQHP => q.sq_head * UTRD_SIZE as u32,
            off::SQTP => q.sq_tail * UTRD_SIZE as u32,
            off::SQRTC => q.sqrtc,
            off::SQCTI => q.sqcti,
            off::SQRTS => q.sqrts,
            off::CQHP => q.cq_head * CQE_SIZE as u32,
            off::CQTP => q.cq_tail * CQE_SIZE as u32,
            off::CQISR => q.cqis,
            off::CQIE => q.cqie,
            off::MCQIACR => q.iacr,
            _ => 0,
        }
    }
}

/// Copy `data` into the PRDT's segments; returns bytes moved.
fn scatter(bus: &mut Bus, prdt: &[(u64, u32)], data: &[u8]) -> usize {
    let mut done = 0;
    for (a, l) in prdt {
        if done == data.len() {
            break;
        }
        let n = (*l as usize).min(data.len() - done);
        bus.write(BusAddr(*a), &data[done..done + n]);
        done += n;
    }
    done
}

/// Read up to `want` bytes from the PRDT's segments.
fn gather(bus: &mut Bus, prdt: &[(u64, u32)], want: usize) -> Vec<u8> {
    let mut v = Vec::with_capacity(want);
    for (a, l) in prdt {
        if v.len() == want {
            break;
        }
        let n = (*l as usize).min(want - v.len());
        let mut b = vec![0u8; n];
        bus.read(BusAddr(*a), &mut b);
        v.extend_from_slice(&b);
    }
    v
}

impl DwordRegs for UfsModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        let qcfg = QCFGPTR as usize * 0x200;
        match offset {
            off::CAP => self.cap(),
            off::MCQCAP => self.mcqcap(),
            off::VER => self.cfg.version,
            off::AHIT => self.ahit,
            off::IS => self.is,
            off::IE => self.ie,
            off::HCS => self.hcs,
            off::HCE => self.hce,
            off::UECPA..=off::UECDME => {
                let i = (offset - off::UECPA) / 4;
                core::mem::take(&mut self.uec[i])
            }
            off::UTRIACR => self.utriacr,
            off::UTRLBA => self.utrlba as u32,
            off::UTRLBAU => (self.utrlba >> 32) as u32,
            off::UTRLDBR => self.utrldbr,
            off::UTRLCLR => 0,
            off::UTRLRSR => self.utrlrsr,
            off::UTMRLBA => self.utmrlba as u32,
            off::UTMRLBAU => (self.utmrlba >> 32) as u32,
            off::UTMRLDBR => self.utmrldbr,
            off::UTMRLRSR => self.utmrlrsr,
            off::UICCMD => self.uiccmd,
            off::UICARG1 => self.uicarg[0],
            off::UICARG2 => self.uicarg[1],
            off::UICARG3 => self.uicarg[2],
            off::MEM_CFG => self.mem_cfg,
            off::MCQ_CFG => self.mcq_cfg_reg,
            o if self.cfg.mcq
                && o >= qcfg
                && o < qcfg + regs::MCQ_QCFG_SIZE * self.queues.len() =>
            {
                self.mcq_cfg_read(o)
            }
            o if self.cfg.mcq
                && (OPR_BASE..OPR_BASE + OPR_STRIDE * self.queues.len()).contains(&o) =>
            {
                self.opr_read(o)
            }
            _ => 0,
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        let qcfg = QCFGPTR as usize * 0x200;
        match offset {
            off::AHIT => self.ahit = v,
            off::IS => self.is &= !v,
            off::IE => self.ie = v,
            off::HCE => {
                if v & 1 != 0 && self.hce & 1 == 0 {
                    self.host_reset();
                    if !self.has_fault(|f| *f == Fault::HceStuck) {
                        let lat = self.cfg.hce_latency;
                        self.schedule(cx, lat, Work::HceReady);
                    }
                } else if v & 1 == 0 {
                    self.hce = 0;
                    self.host_reset();
                    self.work.retain(|(_, w)| !matches!(w, Work::HceReady));
                }
            }
            off::UTRIACR => self.utriacr = v,
            off::UTRLBA => self.utrlba = (self.utrlba & !0xffff_ffff) | u64::from(v),
            off::UTRLBAU => self.utrlba = (self.utrlba & 0xffff_ffff) | (u64::from(v) << 32),
            off::UTRLDBR => {
                let new = v & !self.utrldbr & ((1u64 << self.cfg.nutrs) - 1) as u32;
                self.utrldbr |= new;
                let lat = self.cfg.cmd_latency;
                for s in 0..32u8 {
                    if new & (1 << s) != 0 {
                        self.schedule(cx, lat, Work::Transfer(s));
                    }
                }
            }
            off::UTRLCLR | off::UTMRLCLR if self.has_fault(|f| *f == Fault::ClearStuck) => {}
            off::UTRLCLR => {
                // A 0 bit clears the slot.
                let clear = !v & self.utrldbr;
                self.utrldbr &= !clear;
                self.held
                    .retain(|x| x.slot.is_none_or(|s| clear & (1 << s) == 0));
                self.work
                    .retain(|(_, w)| !matches!(w, Work::Transfer(s) if clear & (1 << s) != 0));
            }
            off::UTRLRSR => self.utrlrsr = v & 1,
            off::UTMRLBA => self.utmrlba = (self.utmrlba & !0xffff_ffff) | u64::from(v),
            off::UTMRLBAU => self.utmrlba = (self.utmrlba & 0xffff_ffff) | (u64::from(v) << 32),
            off::UTMRLDBR => {
                let new = v & !self.utmrldbr & ((1u32 << self.cfg.nutmrs) - 1);
                self.utmrldbr |= new;
                let lat = self.cfg.cmd_latency;
                for s in 0..8u8 {
                    if new & (1 << s) != 0 {
                        self.schedule(cx, lat, Work::Task(s));
                    }
                }
            }
            off::UTMRLCLR => {
                let clear = !v & self.utmrldbr;
                self.utmrldbr &= !clear;
                self.work
                    .retain(|(_, w)| !matches!(w, Work::Task(s) if clear & (1 << s) != 0));
            }
            off::UTMRLRSR => self.utmrlrsr = v & 1,
            off::UICCMD => {
                self.uiccmd = v;
                let lat = self.cfg.uic_latency;
                self.schedule(cx, lat, Work::Uic);
            }
            off::UICARG1 => self.uicarg[0] = v,
            off::UICARG2 => self.uicarg[1] = v,
            off::UICARG3 => self.uicarg[2] = v,
            off::MEM_CFG => self.mem_cfg = v & 0x3,
            off::MCQ_CFG => self.mcq_cfg_reg = v,
            o if self.cfg.mcq
                && o >= qcfg
                && o < qcfg + regs::MCQ_QCFG_SIZE * self.queues.len() =>
            {
                self.mcq_cfg_write(o, v);
            }
            o if self.cfg.mcq
                && (OPR_BASE..OPR_BASE + OPR_STRIDE * self.queues.len()).contains(&o) =>
            {
                self.opr_write(cx, o, v);
            }
            _ => {}
        }
    }
}

impl Device for UfsModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.presence.accepts(offset, width) {
            self.write_dwords(cx, offset, width, value);
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        while let Some(i) = self
            .work
            .iter()
            .enumerate()
            .filter(|(_, (t, _))| *t <= now)
            .min_by_key(|(_, (t, _))| *t)
            .map(|(i, _)| i)
        {
            let (_, w) = self.work.remove(i);
            if !self.presence.is_present() {
                continue;
            }
            match w {
                Work::HceReady => {
                    self.hce = 1;
                    self.hcs |= 0x8;
                }
                Work::Uic => self.run_uic(),
                Work::Transfer(s) => self.run_transfer(cx, s),
                Work::Task(s) => self.run_task(cx, s),
                Work::Sq(q) => self.run_sq(cx, q),
            }
        }
        self.work.iter().map(|(t, _)| *t).min()
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.is & self.ie != 0
    }
}
