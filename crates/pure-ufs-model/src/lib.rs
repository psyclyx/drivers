//! # pure-ufs-model
//!
//! A software UFS host controller (UFSHCI 3.1 / 4.0) with a UFS device
//! behind it, implementing [`pure_sim::Device`], for exercising `pure-ufs`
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
//!   a configurable number of reads); SCSI commands to LU0 as a RAM disk
//!   (TEST UNIT READY, INQUIRY, READ CAPACITY (10)/(16), READ/WRITE
//!   (10)/(16), SYNCHRONIZE CACHE, REQUEST SENSE), CHECK CONDITION with
//!   fixed-format sense for anything else;
//! * fault injection ([`Fault`]): UIC errors, fatal errors, held (never
//!   answered) requests, OCS errors, CHECK CONDITION, link startup
//!   failures, a stuck `fDeviceInit`, a stuck `HCE`, a failing power mode
//!   change, query response codes, and [`UfsModel::vanish`].
//!
//! The model decodes with `pure_ufs::wire` (pure data code shared with the
//! driver); everything about *behaviour* is written here, from the
//! UFSHCI and UFS specifications, independently of the driver.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use pure_hw::{BusAddr, Instant};
use pure_scsi::{
    Cdb, Inquiry, PeripheralType, ReadCapacity10, ReadCapacity16, SenseKey, fixed_sense,
    opcode as scsi_op,
};
use pure_sim::regfile::DwordRegs;
use pure_sim::{Bus, Device, Width};
use pure_ufs::regs::{self, mcq_cfg, mcq_opr, upmcrs};
use pure_ufs::wire::desc::{
    self, DeviceDesc, GeometryDesc, UnitDesc, attr_idn, desc_idn, flag_idn, query_opcode,
    query_result,
};
use pure_ufs::wire::uic::{self, attr, opcode as uic_op, pwr_mode};
use pure_ufs::wire::upiu::{
    self, Header, Query, TaskRequest, TaskResponse, tm_function, tm_response, trans,
};
use pure_ufs::wire::utrd::{
    CQE_SIZE, CqEntry, PRDT_ENTRY_SIZE, UTMRD_REQ_OFFSET, UTMRD_RSP_OFFSET, UTMRD_SIZE,
    UTP_CMD_TYPE_NULLIFIED, UTRD_SIZE, Utrd, ocs,
};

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
            manufacturer_id: 0x0145,
            spec_version: 0x0310,
            queue_depth: 32,
            manufacturer: "PURESIM",
            product: "pure-ufs model",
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
    /// The next transfer request completes with this OCS and no response.
    Ocs(u8),
    /// The next SCSI command answers CHECK CONDITION with this sense key,
    /// ASC and ASCQ.
    CheckCondition(u8, u8, u8),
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
    now: Instant,
    gone: bool,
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
    lu0: Vec<u8>,
    held: Vec<Held>,
    faults: VecDeque<Fault>,
    executed: Vec<Executed>,
    config_desc: Vec<u8>,
    ua_pending: bool,
}

impl UfsModel {
    /// A model built from `cfg`, powered on, controller disabled.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let lu0 = vec![0u8; (cfg.lu0_blocks << cfg.block_shift) as usize];
        let queues = vec![McqQueue::default(); usize::from(cfg.mcq_queues)];
        let mut m = Self {
            now: Instant::ZERO,
            gone: false,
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
            lu0,
            held: Vec::new(),
            faults: VecDeque::new(),
            executed: Vec::new(),
            config_desc: vec![0x90, desc_idn::CONFIGURATION],
            ua_pending: false,
            cfg,
        };
        m.reset_queue_daos();
        m.reset_unipro();
        m.attrs[usize::from(attr_idn::MAX_DATA_IN)] = 0x08;
        m.attrs[usize::from(attr_idn::MAX_DATA_OUT)] = 0x08;
        m.attrs[usize::from(attr_idn::MAX_NUM_OF_RTT)] = 2;
        m.attrs[usize::from(attr_idn::REF_CLK_FREQ)] = desc::ref_clk::MHZ_19_2;
        m.attrs[usize::from(attr_idn::POWER_MODE)] = 0x11;
        m
    }

    fn reset_queue_daos(&mut self) {
        for (i, q) in self.queues.iter_mut().enumerate() {
            let b = (OPR_BASE + OPR_STRIDE * i) as u32;
            q.daos = [b, b + 0x14, b + 0x1C, b + 0x24];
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
        &self.lu0
    }
    /// LU0's contents, mutably.
    pub fn lu0_mut(&mut self) -> &mut [u8] {
        &mut self.lu0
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
        self.gone = true;
    }

    fn take_fault(&mut self, pred: impl Fn(&Fault) -> bool) -> Option<Fault> {
        let i = self.faults.iter().position(pred)?;
        self.faults.remove(i)
    }
    fn has_fault(&self, pred: impl Fn(&Fault) -> bool) -> bool {
        self.faults.iter().any(pred)
    }

    fn schedule(&mut self, after: Duration, w: Work) {
        self.work.push((self.now + after, w));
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
                    self.ua_pending = self.cfg.unit_attention;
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
                self.hibern8 = false;
                pwr = Some(upmcrs::PWR_LOCAL);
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
        if self.take_fault(|f| *f == Fault::Hold).is_some() {
            self.held.push(Held {
                slot,
                queue,
                tag: h.task_tag,
                lun: h.lun,
                ucd,
                aborted: false,
            });
            return None;
        }
        if let Some(Fault::Ocs(o)) = self.take_fault(|f| matches!(f, Fault::Ocs(_))) {
            return Some(o);
        }
        let rsp_addr = ucd + u64::from(utrd.response_upiu_offset) * 4;
        let rsp_len = usize::from(utrd.response_upiu_length) * 4;
        let prdt_addr = ucd + u64::from(utrd.prd_table_offset) * 4;
        let prdt: Vec<(u64, u32)> = (0..u64::from(utrd.prd_table_length))
            .map(|i| {
                let mut e = [0u8; PRDT_ENTRY_SIZE];
                bus.read(BusAddr(prdt_addr + i * PRDT_ENTRY_SIZE as u64), &mut e);
                let (a, l) = pure_ufs::wire::utrd::read_prdt_entry(&e[..], 0);
                (a.0, l)
            })
            .collect();
        let rsp: Vec<u8> = match h.transaction_code {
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
                self.query(&h, &q, &data)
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
                self.scsi(bus, &h, &cdb, exp, &prdt)
            }
            _ => Header {
                transaction_code: trans::REJECT_UPIU,
                task_tag: h.task_tag,
                ..Header::default()
            }
            .encode()
            .to_vec(),
        };
        if rsp.len() > rsp_len {
            return Some(ocs::MISMATCH_RESP_UPIU_SIZE);
        }
        bus.write(BusAddr(rsp_addr), &rsp);
        Some(ocs::SUCCESS)
    }

    fn query(&mut self, h: &Header, q: &Query, data: &[u8]) -> Vec<u8> {
        let mut result = query_result::SUCCESS;
        let mut rq = *q;
        let mut payload: Vec<u8> = Vec::new();
        if let Some(Fault::QueryResponse(r)) =
            self.take_fault(|f| matches!(f, Fault::QueryResponse(_)))
        {
            result = r;
        } else {
            match q.opcode {
                query_opcode::READ_DESC => match self.descriptor(q.idn, q.index) {
                    Some(d) => {
                        let n = d.len().min(usize::from(q.length));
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
                        self.attrs[usize::from(q.idn)] = q.value;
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
        b.extend_from_slice(&payload);
        b
    }

    fn descriptor(&self, idn: u8, index: u8) -> Option<Vec<u8>> {
        let c = &self.cfg;
        match idn {
            desc_idn::DEVICE => Some(
                desc::encode_device(
                    &DeviceDesc {
                        num_lu: 1,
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
                        ..DeviceDesc::default()
                    },
                    0x59,
                )[..0x59]
                    .to_vec(),
            ),
            desc_idn::GEOMETRY => Some(
                desc::encode_geometry(&GeometryDesc {
                    raw_capacity: (c.lu0_blocks << c.block_shift) >> 9,
                    max_num_lun: 0,
                    segment_size: 1024,
                    alloc_unit_size: 1,
                    min_block_size: 8,
                    rpmb_rw_size: 0x40,
                })
                .to_vec(),
            ),
            desc_idn::UNIT => Some(
                desc::encode_unit(&if index == 0 {
                    UnitDesc {
                        unit_index: 0,
                        lu_enable: 1,
                        lu_queue_depth: c.queue_depth,
                        logical_block_size: c.block_shift,
                        logical_block_count: c.lu0_blocks,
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
            desc_idn::POWER => {
                let mut d = vec![0u8; 0x62];
                d[0] = 0x62;
                d[1] = desc_idn::POWER;
                Some(d)
            }
            desc_idn::HEALTH => Some(vec![0x25, desc_idn::HEALTH, 1, 1, 1]),
            _ => None,
        }
    }

    fn check_condition(h: &Header, key: SenseKey, asc: u8, ascq: u8) -> Vec<u8> {
        let rh = Header {
            transaction_code: trans::RESPONSE,
            lun: h.lun,
            task_tag: h.task_tag,
            status: 0x02,
            data_segment_length: 20,
            ..Header::default()
        };
        upiu::response(&rh, 0, &fixed_sense(key, asc, ascq)).to_vec()
    }

    fn scsi(
        &mut self,
        bus: &mut Bus,
        h: &Header,
        cdb16: &[u8; 16],
        exp: u32,
        prdt: &[(u64, u32)],
    ) -> Vec<u8> {
        use pure_scsi::sense::asc;
        if let Some(Fault::CheckCondition(k, a, q)) =
            self.take_fault(|f| matches!(f, Fault::CheckCondition(..)))
        {
            return Self::check_condition(h, SenseKey::from_raw(k), a, q);
        }
        if h.lun != 0 {
            return Self::check_condition(h, SenseKey::IllegalRequest, asc::LUN_NOT_SUPPORTED, 0);
        }
        let op = cdb16[0];
        if self.ua_pending
            && !matches!(
                op,
                scsi_op::INQUIRY | scsi_op::REQUEST_SENSE | scsi_op::REPORT_LUNS
            )
        {
            self.ua_pending = false;
            return Self::check_condition(h, SenseKey::UnitAttention, asc::RESET_OCCURRED, 0);
        }
        let len = match op >> 5 {
            0 => 6,
            1 | 2 => 10,
            5 => 12,
            _ => 16,
        };
        let cdb = Cdb::from_bytes(&cdb16[..len]);
        let bs = 1u64 << self.cfg.block_shift;
        let blocks = self.cfg.lu0_blocks;
        let data_in: Option<Vec<u8>> = match op {
            scsi_op::TEST_UNIT_READY
            | scsi_op::SYNCHRONIZE_CACHE
            | scsi_op::SYNCHRONIZE_CACHE_16 => Some(Vec::new()),
            scsi_op::INQUIRY => {
                let mut v = Inquiry {
                    peripheral_type: PeripheralType::Disk,
                    peripheral_qualifier: 0,
                    removable: false,
                    version: 6,
                    response_data_format: 2,
                    additional_length: 31,
                    vendor: *b"PURESIM ",
                    product: *b"UFS RAM DISK    ",
                    revision: *b"0001",
                }
                .to_bytes()
                .to_vec();
                v.truncate(cdb.allocation_length().unwrap_or(36) as usize);
                Some(v)
            }
            scsi_op::READ_CAPACITY => Some(
                ReadCapacity10 {
                    last_lba: (blocks - 1).min(0xffff_ffff) as u32,
                    block_len: bs as u32,
                }
                .to_bytes()
                .to_vec(),
            ),
            scsi_op::SERVICE_ACTION_IN_16 if cdb16[1] & 0x1f == scsi_op::SAI_READ_CAPACITY_16 => {
                Some(
                    ReadCapacity16 {
                        last_lba: blocks - 1,
                        block_len: bs as u32,
                        protection: None,
                        lbs_per_pbs_exp: 0,
                        lowest_aligned: 0,
                        lbpme: false,
                        lbprz: false,
                    }
                    .to_bytes()
                    .to_vec(),
                )
            }
            scsi_op::REQUEST_SENSE => Some(fixed_sense(SenseKey::NoSense, 0, 0).to_vec()),
            scsi_op::READ_10 | scsi_op::READ_16 => {
                let lba = cdb.lba().unwrap_or(0);
                let n = u64::from(cdb.blocks().unwrap_or(0));
                if lba + n > blocks {
                    return Self::check_condition(
                        h,
                        SenseKey::IllegalRequest,
                        asc::LBA_OUT_OF_RANGE,
                        0,
                    );
                }
                let s = (lba * bs) as usize;
                Some(self.lu0[s..s + (n * bs) as usize].to_vec())
            }
            scsi_op::WRITE_10 | scsi_op::WRITE_16 => {
                let lba = cdb.lba().unwrap_or(0);
                let n = u64::from(cdb.blocks().unwrap_or(0));
                if lba + n > blocks {
                    return Self::check_condition(
                        h,
                        SenseKey::IllegalRequest,
                        asc::LBA_OUT_OF_RANGE,
                        0,
                    );
                }
                let want = (n * bs) as usize;
                let data = gather(bus, prdt, want);
                let got = data.len();
                let s = (lba * bs) as usize;
                self.lu0[s..s + got].copy_from_slice(&data);
                let resid = exp.saturating_sub(got as u32);
                return Self::good(h, resid);
            }
            _ => None,
        };
        let Some(d) = data_in else {
            return Self::check_condition(h, SenseKey::IllegalRequest, asc::INVALID_OPCODE, 0);
        };
        let n = d.len().min(exp as usize);
        let put = scatter(bus, prdt, &d[..n]);
        Self::good(h, exp.saturating_sub(put as u32))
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
            0x00 => {
                q.sq_attr = v;
                q.sq_head = 0;
                q.sq_tail = 0;
                q.sqrts = 0;
            }
            0x04 => q.sq_base = (q.sq_base & !0xffff_ffff) | u64::from(v),
            0x08 => q.sq_base = (q.sq_base & 0xffff_ffff) | (u64::from(v) << 32),
            0x0C => q.daos[0] = v,
            0x10 => q.daos[1] = v,
            0x20 => {
                q.cq_attr = v;
                q.cq_head = 0;
                q.cq_tail = 0;
            }
            0x24 => q.cq_base = (q.cq_base & !0xffff_ffff) | u64::from(v),
            0x28 => q.cq_base = (q.cq_base & 0xffff_ffff) | (u64::from(v) << 32),
            0x2C => q.daos[2] = v,
            0x30 => q.daos[3] = v,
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
            0x00 => q.sq_attr,
            0x04 => q.sq_base as u32,
            0x08 => (q.sq_base >> 32) as u32,
            0x0C => q.daos[0],
            0x10 => q.daos[1],
            0x20 => q.cq_attr,
            0x24 => q.cq_base as u32,
            0x28 => (q.cq_base >> 32) as u32,
            0x2C => q.daos[2],
            0x30 => q.daos[3],
            _ => 0,
        }
    }

    fn opr_write(&mut self, bus: &mut Bus, off: usize, v: u32) {
        let rel = off - OPR_BASE;
        let qi = rel / OPR_STRIDE;
        let Some(q) = self.queues.get_mut(qi) else {
            return;
        };
        match rel % OPR_STRIDE {
            0x04 => {
                q.sq_tail = v / UTRD_SIZE as u32;
                let lat = self.cfg.cmd_latency;
                self.schedule(lat, Work::Sq(qi as u8));
            }
            0x08 => {
                q.sqrtc = v;
                if v & mcq_opr::SQ_ICU != 0 {
                    self.sq_cleanup(bus, qi as u8);
                } else if v & 0x3 == mcq_opr::SQ_STOP {
                    q.sqrts = (q.sqrts | mcq_opr::SQ_STS) & !mcq_opr::SQ_CUS;
                } else if v & 0x3 == mcq_opr::SQ_START {
                    q.sqrts &= !(mcq_opr::SQ_STS | mcq_opr::SQ_CUS);
                    let lat = self.cfg.cmd_latency;
                    self.schedule(lat, Work::Sq(qi as u8));
                }
            }
            0x0C => q.sqcti = v,
            0x1C => q.cq_head = v / CQE_SIZE as u32,
            0x24 => {
                q.cqis &= !v;
                if self.queues.iter().all(|q| q.cqis == 0) {
                    self.is &= !regs::MCQ_CQ_EVENT_STATUS;
                }
            }
            0x28 => q.cqie = v,
            0x2C => q.iacr = v,
            _ => {}
        }
    }

    fn opr_read(&self, off: usize) -> u32 {
        let rel = off - OPR_BASE;
        let Some(q) = self.queues.get(rel / OPR_STRIDE) else {
            return 0;
        };
        match rel % OPR_STRIDE {
            0x00 => q.sq_head * UTRD_SIZE as u32,
            0x04 => q.sq_tail * UTRD_SIZE as u32,
            0x08 => q.sqrtc,
            0x0C => q.sqcti,
            0x10 => q.sqrts,
            0x1C => q.cq_head * CQE_SIZE as u32,
            0x20 => q.cq_tail * CQE_SIZE as u32,
            0x24 => q.cqis,
            0x28 => q.cqie,
            0x2C => q.iacr,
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
    fn read_dword(&mut self, _bus: &mut Bus, offset: usize) -> u32 {
        if self.gone {
            return u32::MAX;
        }
        let qcfg = QCFGPTR as usize * 0x200;
        match offset {
            0x00 => self.cap(),
            0x04 => self.mcqcap(),
            0x08 => self.cfg.version,
            0x18 => self.ahit,
            0x20 => self.is,
            0x24 => self.ie,
            0x30 => self.hcs,
            0x34 => self.hce,
            0x38..=0x48 => {
                let i = (offset - 0x38) / 4;
                core::mem::take(&mut self.uec[i])
            }
            0x4C => self.utriacr,
            0x50 => self.utrlba as u32,
            0x54 => (self.utrlba >> 32) as u32,
            0x58 => self.utrldbr,
            0x5C => 0,
            0x60 => self.utrlrsr,
            0x70 => self.utmrlba as u32,
            0x74 => (self.utmrlba >> 32) as u32,
            0x78 => self.utmrldbr,
            0x80 => self.utmrlrsr,
            0x90 => self.uiccmd,
            0x94 => self.uicarg[0],
            0x98 => self.uicarg[1],
            0x9C => self.uicarg[2],
            0x300 => self.mem_cfg,
            0x380 => self.mcq_cfg_reg,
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

    fn write_dword(&mut self, bus: &mut Bus, offset: usize, v: u32) {
        if self.gone {
            return;
        }
        let qcfg = QCFGPTR as usize * 0x200;
        match offset {
            0x18 => self.ahit = v,
            0x20 => self.is &= !v,
            0x24 => self.ie = v,
            0x34 => {
                if v & 1 != 0 && self.hce & 1 == 0 {
                    self.host_reset();
                    if !self.has_fault(|f| *f == Fault::HceStuck) {
                        let lat = self.cfg.hce_latency;
                        self.schedule(lat, Work::HceReady);
                    }
                } else if v & 1 == 0 {
                    self.hce = 0;
                    self.host_reset();
                    self.work.retain(|(_, w)| !matches!(w, Work::HceReady));
                }
            }
            0x4C => self.utriacr = v,
            0x50 => self.utrlba = (self.utrlba & !0xffff_ffff) | u64::from(v),
            0x54 => self.utrlba = (self.utrlba & 0xffff_ffff) | (u64::from(v) << 32),
            0x58 => {
                let new = v & !self.utrldbr & ((1u64 << self.cfg.nutrs) - 1) as u32;
                self.utrldbr |= new;
                let lat = self.cfg.cmd_latency;
                for s in 0..32u8 {
                    if new & (1 << s) != 0 {
                        self.schedule(lat, Work::Transfer(s));
                    }
                }
            }
            0x5C => {
                // A 0 bit clears the slot.
                let clear = !v & self.utrldbr;
                self.utrldbr &= !clear;
                self.held
                    .retain(|x| x.slot.is_none_or(|s| clear & (1 << s) == 0));
                self.work
                    .retain(|(_, w)| !matches!(w, Work::Transfer(s) if clear & (1 << s) != 0));
            }
            0x60 => self.utrlrsr = v & 1,
            0x70 => self.utmrlba = (self.utmrlba & !0xffff_ffff) | u64::from(v),
            0x74 => self.utmrlba = (self.utmrlba & 0xffff_ffff) | (u64::from(v) << 32),
            0x78 => {
                let new = v & !self.utmrldbr & ((1u32 << self.cfg.nutmrs) - 1);
                self.utmrldbr |= new;
                let lat = self.cfg.cmd_latency;
                for s in 0..8u8 {
                    if new & (1 << s) != 0 {
                        self.schedule(lat, Work::Task(s));
                    }
                }
            }
            0x7C => {
                let clear = !v & self.utmrldbr;
                self.utmrldbr &= !clear;
                self.work
                    .retain(|(_, w)| !matches!(w, Work::Task(s) if clear & (1 << s) != 0));
            }
            0x80 => self.utmrlrsr = v & 1,
            0x90 => {
                self.uiccmd = v;
                let lat = self.cfg.uic_latency;
                self.schedule(lat, Work::Uic);
            }
            0x94 => self.uicarg[0] = v,
            0x98 => self.uicarg[1] = v,
            0x9C => self.uicarg[2] = v,
            0x300 => self.mem_cfg = v & 0x3,
            0x380 => self.mcq_cfg_reg = v,
            o if self.cfg.mcq
                && o >= qcfg
                && o < qcfg + regs::MCQ_QCFG_SIZE * self.queues.len() =>
            {
                self.mcq_cfg_write(o, v);
            }
            o if self.cfg.mcq
                && (OPR_BASE..OPR_BASE + OPR_STRIDE * self.queues.len()).contains(&o) =>
            {
                self.opr_write(bus, o, v);
            }
            _ => {}
        }
    }
}

impl Device for UfsModel {
    fn mmio_read(&mut self, bus: &mut Bus, offset: usize, width: Width) -> u64 {
        if self.gone {
            return width.mask();
        }
        self.read_dwords(bus, offset, width)
    }

    fn mmio_write(&mut self, bus: &mut Bus, offset: usize, width: Width, value: u64) {
        self.write_dwords(bus, offset, width, value);
    }

    fn tick(&mut self, bus: &mut Bus, now: Instant) -> Option<Instant> {
        self.now = now;
        while let Some(i) = self
            .work
            .iter()
            .enumerate()
            .filter(|(_, (t, _))| *t <= now)
            .min_by_key(|(_, (t, _))| *t)
            .map(|(i, _)| i)
        {
            let (_, w) = self.work.remove(i);
            if self.gone {
                continue;
            }
            match w {
                Work::HceReady => {
                    self.hce = 1;
                    self.hcs |= 0x8;
                }
                Work::Uic => self.run_uic(),
                Work::Transfer(s) => self.run_transfer(bus, s),
                Work::Task(s) => self.run_task(bus, s),
                Work::Sq(q) => self.run_sq(bus, q),
            }
        }
        self.work.iter().map(|(t, _)| *t).min()
    }

    fn irq_asserted(&self) -> bool {
        !self.gone && self.is & self.ie != 0
    }
}
