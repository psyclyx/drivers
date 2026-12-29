//! # halos-nvme-model
//!
//! A software NVMe controller implementing [`sim::Device`], derived
//! from the NVMe base specification (1.4/2.0) and the NVM command set, for
//! exercising `halos-nvme` against something that behaves like silicon:
//!
//! * a register file with the spec's read-only / write semantics
//!   (`CAP`, `VS`, `INTMS`/`INTMC`, `CC`, `CSTS`, `AQA`, `ASQ`, `ACQ`,
//!   `CRTO`, doorbells with `CAP.DSTRD` stride);
//! * the enable / disable / shutdown state machine with configurable
//!   `CSTS.RDY` latency;
//! * admin commands: Identify (controller, namespace, active list), Create
//!   and Delete I/O CQ/SQ with the spec's validation, Set/Get Features
//!   (Number of Queues, Async Event Config, Volatile Write Cache and the
//!   usual accept-and-ignore set), Asynchronous Event Request, Abort, Get
//!   Log Page;
//! * NVM commands: Read, Write, Flush, Write Zeroes, Dataset Management
//!   against a `Vec<u8>` per namespace, following PRP1/PRP2/PRP lists and
//!   SGLs (data block, segment, last segment, bit bucket) exactly;
//! * completion generation with correct phase bits, `SQHD` reporting and
//!   CQ-full back-pressure, per-vector interrupt tracking;
//! * fault injection: delayed, failed and dropped completions keyed on
//!   queue and opcode, `CSTS.CFS` assertion, mid-flight controller crash,
//!   device disappearance, asynchronous events.
//!
//! The model decodes commands with `nvme_spec` (and the PCIe queue
//! commands with `nvme::wire`), which is pure data
//! code shared with the driver; everything about *behaviour* (what a
//! controller does with a command) is written here independently from the
//! driver, so the two check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use hw::{BusAddr, Instant};
use nvme::regs::{self, Aqa};
use nvme::wire::admin::{CreateCq, CreateSq, DeleteQueue};
use nvme_spec::admin::{Abort, AsyncEvent, Features, GetLogPage, Identify, opcode as admin_op};
use nvme_spec::features::{NumberOfQueues, fid};
use nvme_spec::identify::{IDENTIFY_SIZE, Lbaf, cns, ctrl_offset, ns_offset, oncs, vwc};
use nvme_spec::nvm::{DatasetManagement, DsmRange, ReadWrite, dsm_attr, opcode as nvm_op};
use nvme_spec::property::{self as prop, Cap, Cc, Csts};
use nvme_spec::sgl::{SglDescriptor, SglType};
use nvme_spec::{Cqe, Sqe, Status, StatusCodeType};
use sim::Ctx;
use sim::regfile::DwordRegs;
use sim::{Bus, Device, Presence, Width};

/// Register offsets, from the driver's map (`nvme::regs::NVME`), as
/// `usize` constants a `match` can use; `_HI` is the upper dword of a
/// 64-bit register.
mod off {
    use nvme::regs;
    pub(crate) const CAP: usize = regs::CAP.offset;
    pub(crate) const CAP_HI: usize = CAP + 4;
    pub(crate) const VS: usize = regs::VS.offset;
    pub(crate) const INTMS: usize = regs::INTMS.offset;
    pub(crate) const INTMC: usize = regs::INTMC.offset;
    pub(crate) const CC: usize = regs::CC.offset;
    pub(crate) const CSTS: usize = regs::CSTS.offset;
    pub(crate) const NSSR: usize = regs::NSSR.offset;
    pub(crate) const AQA: usize = regs::AQA.offset;
    pub(crate) const ASQ: usize = regs::ASQ.offset;
    pub(crate) const ASQ_HI: usize = ASQ + 4;
    pub(crate) const ACQ: usize = regs::ACQ.offset;
    pub(crate) const ACQ_HI: usize = ACQ + 4;
    pub(crate) const CRTO: usize = regs::CRTO.offset;
    pub(crate) const DBS: usize = regs::DBS.offset;
}

/// Static controller properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// `CAP.MQES`: maximum queue entries, 0's based.
    pub mqes: u16,
    /// `CAP.DSTRD`: doorbell stride exponent.
    pub dstrd: u8,
    /// `CAP.TO`: ready timeout in 500 ms units.
    pub to: u8,
    /// `CAP.MPSMIN`.
    pub mpsmin: u8,
    /// `CAP.MPSMAX`.
    pub mpsmax: u8,
    /// `CAP.NSSRS`: NVM Subsystem Reset supported.
    pub nssrs: bool,
    /// `CAP.CSS` bits.
    pub css: u8,
    /// `CAP.CQR`: contiguous queues required.
    pub cqr: bool,
    /// `VS` register value.
    pub version: u32,
    /// If `Some`, `CAP.CRWMS` is set and `CRTO.CRWMT` is this (500 ms units).
    pub crwmt: Option<u16>,
    /// Time from a `CC.EN` write to the corresponding `CSTS.RDY` change.
    pub rdy_latency: Duration,
    /// Time from `CC.SHN` to `CSTS.SHST = complete`.
    pub shutdown_latency: Duration,
    /// Time from fetching a command to posting its completion.
    pub completion_latency: Duration,
    /// How many I/O queue pairs Set Features (Number of Queues) grants.
    pub max_io_queues: u16,
    /// Highest interrupt vector accepted in Create I/O CQ.
    pub max_vectors: u16,
    /// Number of namespaces (`NN`); all are active, NSIDs 1..=nn.
    pub nn: u32,
    /// Blocks per namespace.
    pub ns_blocks: u64,
    /// Block size shift (9 = 512 B, 12 = 4 KiB).
    pub lba_shift: u8,
    /// Identify `SGLS`.
    pub sgls: u32,
    /// Identify `ONCS`.
    pub oncs: u16,
    /// Identify `VWC` bit 0.
    pub vwc: bool,
    /// Identify `MDTS`.
    pub mdts: u8,
    /// Identify `VID`.
    pub vid: u16,
    /// Identify `SSVID`.
    pub ssvid: u16,
    /// Identify `SN`.
    pub sn: &'static str,
    /// Identify `MN`.
    pub mn: &'static str,
    /// Identify `FR`.
    pub fr: &'static str,
    /// Identify `RTD3E`, microseconds.
    pub rtd3e: u32,
    /// Identify `OAES`.
    pub oaes: u32,
    /// Identify `ACL`.
    pub acl: u8,
    /// Identify `AERL`.
    pub aerl: u8,
    /// Identify `SQES`/`CQES` nibbles.
    pub sqes: u8,
    /// Identify `CQES`.
    pub cqes: u8,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            mqes: 1023,
            dstrd: 0,
            to: 30,
            mpsmin: 0,
            mpsmax: 4,
            nssrs: true,
            css: 0x01,
            cqr: true,
            version: prop::version(1, 4, 0),
            crwmt: None,
            rdy_latency: Duration::from_millis(1),
            shutdown_latency: Duration::from_millis(2),
            completion_latency: Duration::ZERO,
            max_io_queues: 8,
            max_vectors: 32,
            nn: 1,
            ns_blocks: 8192,
            lba_shift: 9,
            sgls: 1,
            oncs: oncs::DSM | oncs::WRITE_ZEROES,
            vwc: true,
            mdts: 0,
            vid: 0x1b36,
            ssvid: 0x1af4,
            sn: "PURE0000000000000001",
            mn: "halos-nvme model",
            fr: "1.0",
            rtd3e: 0,
            oaes: 1 << 8,
            acl: 3,
            aerl: 3,
            sqes: 0x66,
            cqes: 0x44,
        }
    }
}

/// A fault to apply to one command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Post the completion `Duration` later than normal.
    Delay(Duration),
    /// Complete with this status instead of executing.
    Fail(Status),
    /// Never complete (the host must time out).
    Drop,
}

/// Which command a [`Fault`] applies to: the first fetched command that
/// matches every `Some` field. Rules are consumed once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultRule {
    /// Submission queue id, or any.
    pub qid: Option<u16>,
    /// Opcode, or any.
    pub opcode: Option<u8>,
    /// What to do.
    pub fault: Fault,
}

/// A command the model fetched, for test assertions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Executed {
    /// Queue it came from.
    pub qid: u16,
    /// The entry.
    pub sqe: Sqe,
    /// What it completed with (before fault injection), or `None` if a
    /// fault dropped it.
    pub status: Option<Status>,
    /// When it was fetched.
    pub at: Instant,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Disabled,
    Enabling { ready_at: Instant },
    Ready,
    Disabling { done_at: Instant },
    ShuttingDown { done_at: Instant },
    ShutDown,
}

#[derive(Debug, Clone)]
struct Sq {
    cqid: u16,
    base: u64,
    size: u32,
    head: u32,
    tail: u32,
    entry_shift: u8,
}

#[derive(Debug, Clone)]
struct Cq {
    base: u64,
    size: u32,
    tail: u32,
    head: u32,
    phase: bool,
    ien: bool,
    vector: u16,
}

impl Cq {
    fn is_full(&self) -> bool {
        (self.tail + 1) % self.size == self.head
    }
    fn is_empty(&self) -> bool {
        self.tail == self.head
    }
}

#[derive(Debug, Clone)]
struct Pending {
    ready_at: Instant,
    sqid: u16,
    cid: u16,
    sq_head: u16,
    status: Status,
    result: u64,
}

/// The controller model.
#[derive(Debug)]
pub struct NvmeModel {
    cfg: ModelConfig,
    presence: Presence,
    cc: Cc,
    cfs: bool,
    nssro: bool,
    intms: u32,
    aqa: Aqa,
    asq: u64,
    acq: u64,
    phase: Phase,
    sqs: BTreeMap<u16, Sq>,
    cqs: BTreeMap<u16, Cq>,
    namespaces: Vec<Vec<u8>>,
    pending: Vec<Pending>,
    aer_cids: Vec<u16>,
    events: VecDeque<u32>,
    aen_cfg: u32,
    wce: bool,
    granted_queues: NumberOfQueues,
    faults: Vec<FaultRule>,
    executed: Vec<Executed>,
    now: Instant,
    /// Number of commands completed.
    pub completions: u64,
    /// Number of host doorbell writes rejected as invalid.
    pub bad_doorbells: u64,
}

impl NvmeModel {
    /// A model with `cfg`.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let ns_bytes = (cfg.ns_blocks << cfg.lba_shift) as usize;
        let namespaces = (0..cfg.nn).map(|_| vec![0u8; ns_bytes]).collect();
        let granted = NumberOfQueues::symmetric(cfg.max_io_queues);
        // BAR0 reaches the doorbells of every queue id the spec allows.
        let window = regs::doorbell_bar_size(u32::from(u16::MAX), u32::from(cfg.dstrd));
        Self {
            cfg,
            presence: Presence::new(window),
            cc: Cc(0),
            cfs: false,
            nssro: false,
            intms: 0,
            aqa: Aqa(0),
            asq: 0,
            acq: 0,
            phase: Phase::Disabled,
            sqs: BTreeMap::new(),
            cqs: BTreeMap::new(),
            namespaces,
            pending: Vec::new(),
            aer_cids: Vec::new(),
            events: VecDeque::new(),
            aen_cfg: 0,
            wce: true,
            granted_queues: granted,
            faults: Vec::new(),
            executed: Vec::new(),
            now: Instant::ZERO,
            completions: 0,
            bad_doorbells: 0,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// The `CAP` register value.
    #[must_use]
    pub fn cap(&self) -> Cap {
        let c = &self.cfg;
        let mut cap = Cap(0)
            .with(Cap::MQES, u64::from(c.mqes))
            .with(Cap::CQR, u64::from(c.cqr))
            .with(Cap::TO, u64::from(c.to))
            .with(Cap::DSTRD, u64::from(c.dstrd))
            .with(Cap::NSSRS, u64::from(c.nssrs))
            .with(Cap::CSS, u64::from(c.css))
            .with(Cap::MPSMIN, u64::from(c.mpsmin))
            .with(Cap::MPSMAX, u64::from(c.mpsmax));
        if c.crwmt.is_some() {
            cap = cap.with(Cap::CRWMS, 1);
        }
        cap
    }

    /// The `CSTS` register value.
    #[must_use]
    pub fn csts(&self) -> Csts {
        let rdy = matches!(
            self.phase,
            Phase::Ready | Phase::Disabling { .. } | Phase::ShuttingDown { .. } | Phase::ShutDown
        );
        let shst = match self.phase {
            Phase::ShuttingDown { .. } => prop::CSTS_SHST_OCCURRING,
            Phase::ShutDown => prop::CSTS_SHST_COMPLETE,
            _ => prop::CSTS_SHST_NORMAL,
        };
        Csts(0)
            .with(Csts::RDY, u32::from(rdy))
            .with(Csts::CFS, u32::from(self.cfs))
            .with(Csts::SHST, shst)
            .with(Csts::NSSRO, u32::from(self.nssro))
    }

    /// The `CC` register value as last written.
    #[must_use]
    pub fn cc(&self) -> Cc {
        self.cc
    }

    /// Is the controller ready to process commands?
    #[must_use]
    pub fn is_ready(&self) -> bool {
        self.phase == Phase::Ready && !self.cfs
    }

    /// Ids of the I/O submission queues that exist.
    #[must_use]
    pub fn io_sq_ids(&self) -> Vec<u16> {
        self.sqs.keys().copied().filter(|&q| q != 0).collect()
    }
    /// Ids of the I/O completion queues that exist.
    #[must_use]
    pub fn io_cq_ids(&self) -> Vec<u16> {
        self.cqs.keys().copied().filter(|&q| q != 0).collect()
    }

    /// Backing store of namespace `nsid` (1-based).
    #[must_use]
    pub fn namespace(&self, nsid: u32) -> &[u8] {
        &self.namespaces[nsid as usize - 1]
    }
    /// Mutable backing store of namespace `nsid`.
    pub fn namespace_mut(&mut self, nsid: u32) -> &mut Vec<u8> {
        &mut self.namespaces[nsid as usize - 1]
    }

    /// Every command fetched so far.
    #[must_use]
    pub fn executed(&self) -> &[Executed] {
        &self.executed
    }
    /// Forget the executed-command log.
    pub fn clear_executed(&mut self) {
        self.executed.clear();
    }

    /// Completions waiting to be posted (delayed, or blocked on a full CQ).
    #[must_use]
    pub fn pending_completions(&self) -> usize {
        self.pending.len()
    }

    /// Outstanding Asynchronous Event Requests.
    #[must_use]
    pub fn outstanding_aers(&self) -> usize {
        self.aer_cids.len()
    }

    /// The Asynchronous Event Configuration the host set.
    #[must_use]
    pub fn aen_config(&self) -> u32 {
        self.aen_cfg
    }

    // -- fault injection -------------------------------------------------

    /// Apply `rule` to the next matching command.
    pub fn inject(&mut self, rule: FaultRule) {
        self.faults.push(rule);
    }
    /// Assert `CSTS.CFS`; the controller stops processing commands.
    pub fn set_fatal(&mut self) {
        self.cfs = true;
    }
    /// Simulate the controller resetting itself mid-flight: everything in
    /// flight is lost, `CSTS.RDY` drops, `CSTS.CFS` is set.
    pub fn crash(&mut self) {
        self.reset_queues();
        // RDY drops and CFS rises; CC.EN still reads 1, so the host's
        // CC.EN = 0 write is a Controller Level Reset that clears CFS (§3.7.2).
        self.phase = Phase::Disabled;
        self.cfs = true;
    }
    /// The device falls off the bus: every register reads all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Post an asynchronous event (completion DW0 = `result`). Delivered
    /// through an outstanding AER if there is one, else queued.
    pub fn raise_event(&mut self, result: u32) {
        if let Some(cid) = self.aer_cids.first().copied() {
            self.aer_cids.remove(0);
            let sq_head = self.sqs.get(&0).map_or(0, |s| s.head as u16);
            self.pending.push(Pending {
                ready_at: self.now,
                sqid: 0,
                cid,
                sq_head,
                status: Status::SUCCESS,
                result: u64::from(result),
            });
        } else {
            self.events.push_back(result);
        }
    }

    // -- register file ---------------------------------------------------

    fn dword(&self, off: usize) -> u32 {
        let cap = self.cap().raw();
        match off {
            off::CAP => cap as u32,
            off::CAP_HI => (cap >> 32) as u32,
            off::VS => self.cfg.version,
            off::INTMS | off::INTMC => self.intms,
            off::CC => self.cc.raw(),
            off::CSTS => self.csts().raw(),
            off::AQA => self.aqa.raw(),
            off::ASQ => self.asq as u32,
            off::ASQ_HI => (self.asq >> 32) as u32,
            off::ACQ => self.acq as u32,
            off::ACQ_HI => (self.acq >> 32) as u32,
            off::CRTO => self.cfg.crwmt.map_or(0, u32::from),
            _ => 0,
        }
    }

    fn write_reg(&mut self, bus: &mut Bus, off: usize, v: u32) {
        match off {
            off::INTMS => self.intms |= v,
            off::INTMC => self.intms &= !v,
            off::CC => self.write_cc(bus, Cc(v)),
            off::CSTS => {
                if Csts(v).is_set(Csts::NSSRO) {
                    self.nssro = false;
                }
            }
            off::NSSR => {
                if v == prop::NSSR_MAGIC && self.cfg.nssrs {
                    self.subsystem_reset();
                }
            }
            off::AQA => {
                if !self.cc.is_set(Cc::EN) {
                    self.aqa = Aqa(v);
                }
            }
            off::ASQ => self.asq = (self.asq & !0xffff_ffff) | u64::from(v),
            off::ASQ_HI => self.asq = (self.asq & 0xffff_ffff) | (u64::from(v) << 32),
            off::ACQ => self.acq = (self.acq & !0xffff_ffff) | u64::from(v),
            off::ACQ_HI => self.acq = (self.acq & 0xffff_ffff) | (u64::from(v) << 32),
            o if o >= off::DBS => self.write_doorbell(bus, o, v),
            _ => {}
        }
    }

    fn subsystem_reset(&mut self) {
        self.reset_queues();
        self.phase = Phase::Disabled;
        self.cc = Cc(0);
        self.cfs = false;
        self.nssro = true;
        self.intms = 0;
    }

    fn reset_queues(&mut self) {
        self.sqs.clear();
        self.cqs.clear();
        self.pending.clear();
        self.aer_cids.clear();
        self.events.clear();
    }

    fn write_cc(&mut self, _bus: &mut Bus, new: Cc) {
        let old = self.cc;
        self.cc = new;
        let was_en = old.is_set(Cc::EN);
        let en = new.is_set(Cc::EN);
        match (was_en, en) {
            (false, true) => {
                if !matches!(self.phase, Phase::Disabled) {
                    return;
                }
                let mps = new.get(Cc::MPS) as u8;
                if mps < self.cfg.mpsmin || mps > self.cfg.mpsmax {
                    self.cfs = true;
                    return;
                }
                if new.get(Cc::IOCQES) != 4 && new.get(Cc::IOCQES) != 0 {
                    self.cfs = true;
                    return;
                }
                let depth_sq = self.aqa.get(Aqa::ASQS) + 1;
                let depth_cq = self.aqa.get(Aqa::ACQS) + 1;
                if depth_sq < 2 || depth_cq < 2 || self.asq == 0 || self.acq == 0 {
                    self.cfs = true;
                    return;
                }
                self.sqs.insert(
                    0,
                    Sq {
                        cqid: 0,
                        base: self.asq,
                        size: depth_sq,
                        head: 0,
                        tail: 0,
                        entry_shift: 6,
                    },
                );
                self.cqs.insert(
                    0,
                    Cq {
                        base: self.acq,
                        size: depth_cq,
                        tail: 0,
                        head: 0,
                        phase: true,
                        ien: true,
                        vector: 0,
                    },
                );
                self.phase = Phase::Enabling {
                    ready_at: self.now + self.cfg.rdy_latency,
                };
            }
            (true, false) => {
                // Controller Level Reset: everything but persistent state goes,
                // including a fatal status.
                self.phase = Phase::Disabling {
                    done_at: self.now + self.cfg.rdy_latency,
                };
            }
            (true, true) => {
                let shn = new.get(Cc::SHN);
                if shn != 0 && self.phase == Phase::Ready {
                    self.phase = Phase::ShuttingDown {
                        done_at: self.now + self.cfg.shutdown_latency,
                    };
                }
            }
            (false, false) => {}
        }
    }

    fn write_doorbell(&mut self, bus: &mut Bus, off: usize, v: u32) {
        let stride = 4usize << self.cfg.dstrd;
        let rel = off - off::DBS;
        if !rel.is_multiple_of(stride) {
            self.bad_doorbells += 1;
            return;
        }
        let idx = rel / stride;
        let qid = (idx / 2) as u16;
        let is_cq = idx % 2 == 1;
        if is_cq {
            match self.cqs.get_mut(&qid) {
                Some(cq) if v < cq.size => {
                    cq.head = v;
                    // Room may have opened for blocked completions.
                    self.deliver(bus);
                }
                _ => {
                    self.bad_doorbells += 1;
                    self.cfs = true;
                }
            }
        } else {
            match self.sqs.get_mut(&qid) {
                Some(sq) if v < sq.size => sq.tail = v,
                _ => {
                    self.bad_doorbells += 1;
                    self.cfs = true;
                }
            }
        }
    }

    // -- command processing ----------------------------------------------

    fn page_size(&self) -> u64 {
        1u64 << (12 + self.cc.get(Cc::MPS))
    }

    fn process_queues(&mut self, bus: &mut Bus) {
        if !self.is_ready() {
            return;
        }
        let qids: Vec<u16> = self.sqs.keys().copied().collect();
        for qid in qids {
            while let Some(sq) = self.sqs.get_mut(&qid) {
                if sq.head == sq.tail {
                    break;
                }
                let mut raw = vec![0u8; 1usize << sq.entry_shift];
                bus.read(
                    BusAddr(sq.base + (u64::from(sq.head) << sq.entry_shift)),
                    &mut raw,
                );
                sq.head = (sq.head + 1) % sq.size;
                let sq_head = sq.head as u16;
                let sqe = Sqe::from_bytes(&raw).expect("entry is at least 64 bytes");
                self.execute(bus, qid, sq_head, sqe);
                if !self.is_ready() {
                    return;
                }
            }
        }
    }

    fn take_fault(&mut self, qid: u16, opcode: u8) -> Option<Fault> {
        let pos = self
            .faults
            .iter()
            .position(|r| r.qid.is_none_or(|q| q == qid) && r.opcode.is_none_or(|o| o == opcode))?;
        Some(self.faults.remove(pos).fault)
    }

    fn execute(&mut self, bus: &mut Bus, qid: u16, sq_head: u16, sqe: Sqe) {
        let fault = self.take_fault(qid, sqe.opcode());
        let (status, result) = match fault {
            Some(Fault::Fail(s)) => (s, 0),
            _ => {
                if qid == 0 {
                    let Some(r) = self.exec_admin(bus, sqe) else {
                        // AER: held until an event arrives.
                        self.executed.push(Executed {
                            qid,
                            sqe,
                            status: None,
                            at: self.now,
                        });
                        return;
                    };
                    r
                } else {
                    self.exec_io(bus, sqe)
                }
            }
        };
        self.executed.push(Executed {
            qid,
            sqe,
            status: if matches!(fault, Some(Fault::Drop)) {
                None
            } else {
                Some(status)
            },
            at: self.now,
        });
        let mut ready_at = self.now + self.cfg.completion_latency;
        match fault {
            Some(Fault::Drop) => return,
            Some(Fault::Delay(d)) => ready_at = ready_at + d,
            _ => {}
        }
        self.pending.push(Pending {
            ready_at,
            sqid: qid,
            cid: sqe.cid(),
            sq_head,
            status,
            result,
        });
    }

    /// Post every due completion whose CQ has room, in order.
    fn deliver(&mut self, bus: &mut Bus) {
        let now = self.now;
        let mut i = 0;
        while i < self.pending.len() {
            let p = &self.pending[i];
            if p.ready_at > now {
                i += 1;
                continue;
            }
            let Some(cqid) = self.sqs.get(&p.sqid).map(|s| s.cqid) else {
                // Queue deleted underneath: drop silently.
                self.pending.remove(i);
                continue;
            };
            let Some(cq) = self.cqs.get_mut(&cqid) else {
                self.pending.remove(i);
                continue;
            };
            if cq.is_full() {
                i += 1;
                continue;
            }
            let p = self.pending.remove(i);
            let cqe = Cqe::new(p.cid, p.sqid, p.sq_head, p.status, cq.phase, p.result);
            bus.write(BusAddr(cq.base + u64::from(cq.tail) * 16), cqe.as_bytes());
            cq.tail += 1;
            if cq.tail == cq.size {
                cq.tail = 0;
                cq.phase = !cq.phase;
            }
            self.completions += 1;
        }
    }

    fn next_wake(&self) -> Option<Instant> {
        let mut next: Option<Instant> = match self.phase {
            Phase::Enabling { ready_at } => Some(ready_at),
            Phase::Disabling { done_at } | Phase::ShuttingDown { done_at } => Some(done_at),
            _ => None,
        };
        for p in &self.pending {
            if p.ready_at > self.now {
                next = Some(next.map_or(p.ready_at, |n| n.min(p.ready_at)));
            }
        }
        next
    }

    fn advance_phase(&mut self) {
        match self.phase {
            Phase::Enabling { ready_at } if ready_at <= self.now => self.phase = Phase::Ready,
            Phase::Disabling { done_at } if done_at <= self.now => {
                self.reset_queues();
                self.cfs = false;
                self.phase = Phase::Disabled;
            }
            Phase::ShuttingDown { done_at } if done_at <= self.now => self.phase = Phase::ShutDown,
            _ => {}
        }
    }

    // -- admin commands --------------------------------------------------

    fn exec_admin(&mut self, bus: &mut Bus, sqe: Sqe) -> Option<(Status, u64)> {
        let op = sqe.opcode();
        Some(match op {
            admin_op::IDENTIFY => self.admin_identify(bus, sqe),
            admin_op::CREATE_CQ => self.admin_create_cq(sqe),
            admin_op::CREATE_SQ => self.admin_create_sq(sqe),
            admin_op::DELETE_SQ => self.admin_delete_sq(sqe),
            admin_op::DELETE_CQ => self.admin_delete_cq(sqe),
            admin_op::SET_FEATURES => self.admin_set_features(sqe),
            admin_op::GET_FEATURES => self.admin_get_features(sqe),
            admin_op::ASYNC_EVENT_REQUEST => {
                if self.aer_cids.len() > usize::from(self.cfg.aerl) {
                    (Status::ASYNC_LIMIT, 0)
                } else if let Some(ev) = self.events.pop_front() {
                    (Status::SUCCESS, u64::from(ev))
                } else {
                    self.aer_cids.push(sqe.cid());
                    return None;
                }
            }
            admin_op::ABORT => self.admin_abort(sqe),
            admin_op::GET_LOG_PAGE => self.admin_get_log_page(bus, sqe),
            _ => (Status::INVALID_OPCODE.with_dnr(), 0),
        })
    }

    fn admin_identify(&mut self, bus: &mut Bus, sqe: Sqe) -> (Status, u64) {
        let id = Identify::decode(&sqe).expect("opcode checked");
        let mut data = vec![0u8; IDENTIFY_SIZE];
        match id.cns {
            cns::CTRL => self.fill_id_ctrl(&mut data),
            cns::NS => {
                if id.nsid == 0 || id.nsid > self.cfg.nn {
                    return (Status::INVALID_NS.with_dnr(), 0);
                }
                self.fill_id_ns(&mut data);
            }
            cns::NS_ACTIVE_LIST => {
                for (n, nsid) in ((id.nsid + 1)..=self.cfg.nn).take(1024).enumerate() {
                    data[n * 4..n * 4 + 4].copy_from_slice(&nsid.to_le_bytes());
                }
            }
            _ => return (Status::INVALID_FIELD.with_dnr(), 0),
        }
        match self.dma_write(bus, &sqe, &data) {
            Ok(()) => (Status::SUCCESS, 0),
            Err(s) => (s, 0),
        }
    }

    fn fill_id_ctrl(&self, d: &mut [u8]) {
        let c = &self.cfg;
        let put16 =
            |d: &mut [u8], off: usize, v: u16| d[off..off + 2].copy_from_slice(&v.to_le_bytes());
        let put32 =
            |d: &mut [u8], off: usize, v: u32| d[off..off + 4].copy_from_slice(&v.to_le_bytes());
        let puts = |d: &mut [u8], off: usize, len: usize, s: &str| {
            let mut b = vec![b' '; len];
            b[..s.len()].copy_from_slice(s.as_bytes());
            d[off..off + len].copy_from_slice(&b);
        };
        put16(d, ctrl_offset::VID, c.vid);
        put16(d, ctrl_offset::SSVID, c.ssvid);
        puts(d, ctrl_offset::SN, 20, c.sn);
        puts(d, ctrl_offset::MN, 40, c.mn);
        puts(d, ctrl_offset::FR, 8, c.fr);
        d[ctrl_offset::MDTS] = c.mdts;
        put16(d, ctrl_offset::CNTLID, 1);
        put32(d, ctrl_offset::VER, c.version);
        put32(d, ctrl_offset::RTD3E, c.rtd3e);
        put32(d, ctrl_offset::OAES, c.oaes);
        put16(d, ctrl_offset::OACS, 0);
        d[ctrl_offset::ACL] = c.acl;
        d[ctrl_offset::AERL] = c.aerl;
        d[ctrl_offset::FRMW] = 0x03;
        d[ctrl_offset::LPA] = 0x02;
        d[ctrl_offset::ELPE] = 63;
        d[ctrl_offset::SQES] = c.sqes;
        d[ctrl_offset::CQES] = c.cqes;
        put32(d, ctrl_offset::NN, c.nn);
        put16(d, ctrl_offset::ONCS, c.oncs);
        d[ctrl_offset::VWC] = if c.vwc { vwc::PRESENT } else { 0 };
        put32(d, ctrl_offset::SGLS, c.sgls);
        put32(d, ctrl_offset::MNAN, c.nn);
        let nqn = b"nqn.2026-11.org.halos-nvme:model";
        d[ctrl_offset::SUBNQN..ctrl_offset::SUBNQN + nqn.len()].copy_from_slice(nqn);
    }

    fn fill_id_ns(&self, d: &mut [u8]) {
        let c = &self.cfg;
        d[ns_offset::NSZE..ns_offset::NSZE + 8].copy_from_slice(&c.ns_blocks.to_le_bytes());
        d[ns_offset::NCAP..ns_offset::NCAP + 8].copy_from_slice(&c.ns_blocks.to_le_bytes());
        d[ns_offset::NUSE..ns_offset::NUSE + 8].copy_from_slice(&c.ns_blocks.to_le_bytes());
        d[ns_offset::NLBAF] = 1;
        d[ns_offset::FLBAS] = 1;
        d[ns_offset::DLFEAT] = 0x01; // deallocated blocks read zeros
        let f0 = Lbaf {
            ms: 0,
            ds: 9,
            rp: 0,
        }
        .to_bytes();
        let f1 = Lbaf {
            ms: 0,
            ds: c.lba_shift,
            rp: 0,
        }
        .to_bytes();
        d[ns_offset::LBAF..ns_offset::LBAF + 4].copy_from_slice(&f0);
        d[ns_offset::LBAF + 4..ns_offset::LBAF + 8].copy_from_slice(&f1);
        d[ns_offset::EUI64..ns_offset::EUI64 + 8]
            .copy_from_slice(&[0x50, 0x55, 0x52, 0x45, 0, 0, 0, 1]);
    }

    fn check_qid(&self, qid: u16) -> Result<(), Status> {
        if qid == 0 || qid > self.cfg.max_io_queues {
            return Err(Status::QID_INVALID.with_dnr());
        }
        Ok(())
    }

    fn check_qsize(&self, size: u16) -> Result<u32, Status> {
        // size is 1-based here; wire is 0's based. 0 entries (wire 0xffff+1)
        // cannot happen; 1 entry is invalid (§5.4: "a value of 0h is invalid").
        if size < 2 || u32::from(size) > u32::from(self.cfg.mqes) + 1 {
            return Err(Status::QUEUE_SIZE.with_dnr());
        }
        Ok(u32::from(size))
    }

    fn admin_create_cq(&mut self, sqe: Sqe) -> (Status, u64) {
        let c = CreateCq::decode(&sqe).expect("opcode checked");
        if let Err(s) = self.check_qid(c.qid) {
            return (s, 0);
        }
        if self.cqs.contains_key(&c.qid) {
            return (Status::QID_INVALID.with_dnr(), 0);
        }
        let size = match self.check_qsize(c.size) {
            Ok(s) => s,
            Err(s) => return (s, 0),
        };
        if c.vector >= self.cfg.max_vectors {
            return (Status::INVALID_VECTOR.with_dnr(), 0);
        }
        if !CreateCq::phys_contig(&sqe) && self.cfg.cqr {
            return (Status::INVALID_FIELD.with_dnr(), 0);
        }
        if c.addr == 0 || !c.addr.is_multiple_of(self.page_size()) {
            return (Status::INVALID_FIELD.with_dnr(), 0);
        }
        self.cqs.insert(
            c.qid,
            Cq {
                base: c.addr,
                size,
                tail: 0,
                head: 0,
                phase: true,
                ien: c.irq_enabled,
                vector: c.vector,
            },
        );
        (Status::SUCCESS, 0)
    }

    fn admin_create_sq(&mut self, sqe: Sqe) -> (Status, u64) {
        let c = CreateSq::decode(&sqe).expect("opcode checked");
        if let Err(s) = self.check_qid(c.qid) {
            return (s, 0);
        }
        if self.sqs.contains_key(&c.qid) {
            return (Status::QID_INVALID.with_dnr(), 0);
        }
        let size = match self.check_qsize(c.size) {
            Ok(s) => s,
            Err(s) => return (s, 0),
        };
        if c.cqid == 0 || !self.cqs.contains_key(&c.cqid) {
            return (Status::CQ_INVALID.with_dnr(), 0);
        }
        if c.addr == 0 || !c.addr.is_multiple_of(self.page_size()) {
            return (Status::INVALID_FIELD.with_dnr(), 0);
        }
        let entry_shift = match self.cc.get(Cc::IOSQES) {
            0 => 6,
            s => s as u8,
        };
        self.sqs.insert(
            c.qid,
            Sq {
                cqid: c.cqid,
                base: c.addr,
                size,
                head: 0,
                tail: 0,
                entry_shift,
            },
        );
        (Status::SUCCESS, 0)
    }

    fn admin_delete_sq(&mut self, sqe: Sqe) -> (Status, u64) {
        let d = DeleteQueue::decode(&sqe).expect("opcode checked");
        if d.qid == 0 || self.sqs.remove(&d.qid).is_none() {
            return (Status::QID_INVALID.with_dnr(), 0);
        }
        // Outstanding commands on a deleted SQ are aborted (§5.6).
        self.pending.retain(|p| p.sqid != d.qid);
        (Status::SUCCESS, 0)
    }

    fn admin_delete_cq(&mut self, sqe: Sqe) -> (Status, u64) {
        let d = DeleteQueue::decode(&sqe).expect("opcode checked");
        if d.qid == 0 || !self.cqs.contains_key(&d.qid) {
            return (Status::QID_INVALID.with_dnr(), 0);
        }
        if self.sqs.values().any(|s| s.cqid == d.qid) {
            return (Status::INVALID_QUEUE.with_dnr(), 0);
        }
        self.cqs.remove(&d.qid);
        (Status::SUCCESS, 0)
    }

    fn admin_set_features(&mut self, sqe: Sqe) -> (Status, u64) {
        let f = Features::decode(&sqe).expect("opcode checked");
        match f.fid {
            fid::NUM_QUEUES => {
                let req = NumberOfQueues::from_dword(f.dword11);
                let g = NumberOfQueues {
                    nsq: req.nsq.min(self.cfg.max_io_queues),
                    ncq: req.ncq.min(self.cfg.max_io_queues),
                };
                self.granted_queues = g;
                (Status::SUCCESS, u64::from(g.to_dword()))
            }
            fid::ASYNC_EVENT => {
                self.aen_cfg = f.dword11;
                (Status::SUCCESS, 0)
            }
            fid::VOLATILE_WC => {
                if !self.cfg.vwc {
                    return (Status::INVALID_FIELD.with_dnr(), 0);
                }
                self.wce = f.dword11 & 1 != 0;
                (Status::SUCCESS, 0)
            }
            fid::ARBITRATION
            | fid::POWER_MGMT
            | fid::TEMP_THRESH
            | fid::ERR_RECOVERY
            | fid::IRQ_COALESCE
            | fid::IRQ_CONFIG
            | fid::WRITE_ATOMIC
            | fid::HOST_MEM_BUF
            | fid::TIMESTAMP
            | fid::KATO
            | fid::HOST_BEHAVIOR => (Status::SUCCESS, 0),
            _ => (Status::INVALID_FIELD.with_dnr(), 0),
        }
    }

    fn admin_get_features(&mut self, sqe: Sqe) -> (Status, u64) {
        let f = Features::decode(&sqe).expect("opcode checked");
        match f.fid {
            fid::NUM_QUEUES => (Status::SUCCESS, u64::from(self.granted_queues.to_dword())),
            fid::ASYNC_EVENT => (Status::SUCCESS, u64::from(self.aen_cfg)),
            fid::VOLATILE_WC => (Status::SUCCESS, u64::from(self.wce)),
            fid::ARBITRATION
            | fid::POWER_MGMT
            | fid::TEMP_THRESH
            | fid::ERR_RECOVERY
            | fid::IRQ_COALESCE
            | fid::IRQ_CONFIG
            | fid::WRITE_ATOMIC
            | fid::HOST_MEM_BUF
            | fid::TIMESTAMP
            | fid::KATO
            | fid::HOST_BEHAVIOR => (Status::SUCCESS, 0),
            _ => (Status::INVALID_FIELD.with_dnr(), 0),
        }
    }

    fn admin_abort(&mut self, sqe: Sqe) -> (Status, u64) {
        let a = Abort::decode(&sqe).expect("opcode checked");
        if a.sqid != 0 && !self.sqs.contains_key(&a.sqid) {
            return (Status::QID_INVALID.with_dnr(), 0);
        }
        // Abort a delayed command if we still hold it.
        if let Some(pos) = self
            .pending
            .iter()
            .position(|p| p.sqid == a.sqid && p.cid == a.cid)
        {
            let p = &mut self.pending[pos];
            p.status = Status::ABORT_REQ;
            p.ready_at = self.now;
            return (Status::SUCCESS, 0);
        }
        // Not found: "command not aborted" (DW0 bit 0 set).
        (Status::SUCCESS, 1)
    }

    fn admin_get_log_page(&mut self, bus: &mut Bus, sqe: Sqe) -> (Status, u64) {
        let g = GetLogPage::decode(&sqe).expect("opcode checked");
        match g.lid {
            0x01..=0x06 => {}
            _ => return (Status::INVALID_LOG_PAGE.with_dnr(), 0),
        }
        let data = vec![0u8; g.len as usize];
        match self.dma_write(bus, &sqe, &data) {
            Ok(()) => (Status::SUCCESS, 0),
            Err(s) => (s, 0),
        }
    }

    // -- I/O commands ----------------------------------------------------

    fn exec_io(&mut self, bus: &mut Bus, sqe: Sqe) -> (Status, u64) {
        let op = sqe.opcode();
        let nsid = sqe.nsid();
        if op == nvm_op::FLUSH {
            if nsid != 0xffff_ffff && (nsid == 0 || nsid > self.cfg.nn) {
                return (Status::INVALID_NS.with_dnr(), 0);
            }
            return (Status::SUCCESS, 0);
        }
        if nsid == 0 || nsid > self.cfg.nn {
            return (Status::INVALID_NS.with_dnr(), 0);
        }
        match op {
            nvm_op::READ | nvm_op::WRITE | nvm_op::WRITE_ZEROES => {
                let rw = ReadWrite::decode(&sqe).expect("opcode checked");
                if op == nvm_op::WRITE_ZEROES && self.cfg.oncs & oncs::WRITE_ZEROES == 0 {
                    return (Status::INVALID_OPCODE.with_dnr(), 0);
                }
                let shift = self.cfg.lba_shift;
                if rw.slba.saturating_add(u64::from(rw.nlb)) > self.cfg.ns_blocks {
                    return (Status::LBA_RANGE.with_dnr(), 0);
                }
                let off = (rw.slba << shift) as usize;
                let len = (u64::from(rw.nlb) << shift) as usize;
                let status = match op {
                    nvm_op::READ => {
                        let data = self.namespaces[nsid as usize - 1][off..off + len].to_vec();
                        self.dma_write(bus, &sqe, &data)
                    }
                    nvm_op::WRITE => {
                        let mut data = vec![0u8; len];
                        self.dma_read(bus, &sqe, &mut data).map(|()| {
                            self.namespaces[nsid as usize - 1][off..off + len]
                                .copy_from_slice(&data);
                        })
                    }
                    _ => {
                        self.namespaces[nsid as usize - 1][off..off + len].fill(0);
                        Ok(())
                    }
                };
                (status.err().unwrap_or(Status::SUCCESS), 0)
            }
            nvm_op::DSM => {
                if self.cfg.oncs & oncs::DSM == 0 {
                    return (Status::INVALID_OPCODE.with_dnr(), 0);
                }
                let d = DatasetManagement::decode(&sqe).expect("opcode checked");
                let mut data = vec![0u8; d.nr_ranges as usize * DsmRange::SIZE];
                if let Err(s) = self.dma_read(bus, &sqe, &mut data) {
                    return (s, 0);
                }
                if d.attributes & dsm_attr::AD != 0 {
                    let shift = self.cfg.lba_shift;
                    for i in 0..d.nr_ranges as usize {
                        let r = DsmRange::from_bytes(data[i * 16..i * 16 + 16].try_into().unwrap());
                        if r.slba.saturating_add(u64::from(r.nlb)) > self.cfg.ns_blocks {
                            return (Status::LBA_RANGE.with_dnr(), 0);
                        }
                        let off = (r.slba << shift) as usize;
                        let len = (u64::from(r.nlb) << shift) as usize;
                        self.namespaces[nsid as usize - 1][off..off + len].fill(0);
                    }
                }
                (Status::SUCCESS, 0)
            }
            _ => (Status::INVALID_OPCODE.with_dnr(), 0),
        }
    }

    // -- data pointers ---------------------------------------------------

    /// Resolve the command's data pointer into `(bus address, len)` chunks
    /// covering exactly `total` bytes. A `None` address is a bit bucket.
    fn resolve_dptr(
        &self,
        bus: &Bus,
        sqe: &Sqe,
        total: usize,
    ) -> Result<Vec<(Option<u64>, usize)>, Status> {
        if sqe.uses_sgl() {
            let desc = SglDescriptor::from_bytes(sqe.dptr());
            let mut out = Vec::new();
            Self::walk_sgl(bus, desc, &mut out, 0)?;
            let sum: usize = out.iter().map(|c| c.1).sum();
            if sum != total {
                return Err(Status::SGL_INVALID_DATA.with_dnr());
            }
            Ok(out)
        } else {
            self.walk_prps(bus, sqe.prp1(), sqe.prp2(), total)
        }
    }

    fn walk_prps(
        &self,
        bus: &Bus,
        prp1: u64,
        prp2: u64,
        total: usize,
    ) -> Result<Vec<(Option<u64>, usize)>, Status> {
        let page = self.page_size();
        let mask = page - 1;
        let mut out = Vec::new();
        if total == 0 {
            return Ok(out);
        }
        if prp1 & 3 != 0 {
            return Err(Status::PRP_INVALID_OFFSET.with_dnr());
        }
        let first = ((page - (prp1 & mask)) as usize).min(total);
        out.push((Some(prp1), first));
        let mut rem = total - first;
        if rem == 0 {
            return Ok(out);
        }
        if rem as u64 <= page {
            if prp2 & mask != 0 {
                return Err(Status::PRP_INVALID_OFFSET.with_dnr());
            }
            out.push((Some(prp2), rem));
            return Ok(out);
        }
        if prp2 & 7 != 0 {
            return Err(Status::PRP_INVALID_OFFSET.with_dnr());
        }
        let mut p = prp2;
        while rem > 0 {
            let e = bus.read_u64_le(BusAddr(p));
            let last_in_page = p & mask == page - 8;
            if last_in_page && rem as u64 > page {
                p = e;
                if p & mask != 0 {
                    return Err(Status::PRP_INVALID_OFFSET.with_dnr());
                }
                continue;
            }
            if e & mask != 0 {
                return Err(Status::PRP_INVALID_OFFSET.with_dnr());
            }
            let n = (page as usize).min(rem);
            out.push((Some(e), n));
            rem -= n;
            p += 8;
        }
        Ok(out)
    }

    fn walk_sgl(
        bus: &Bus,
        desc: SglDescriptor,
        out: &mut Vec<(Option<u64>, usize)>,
        depth: u32,
    ) -> Result<(), Status> {
        if depth > 8 {
            return Err(Status::SGL_INVALID_LAST.with_dnr());
        }
        match desc.kind {
            SglType::DataBlock => out.push((Some(desc.addr), desc.length as usize)),
            SglType::BitBucket => out.push((None, desc.length as usize)),
            SglType::Segment | SglType::LastSegment => {
                if desc.length == 0 || !desc.length.is_multiple_of(16) {
                    return Err(Status::SGL_INVALID_LAST.with_dnr());
                }
                let n = desc.entries() as usize;
                let mut raw = vec![0u8; n * 16];
                bus.read(BusAddr(desc.addr), &mut raw);
                for i in 0..n {
                    let d = SglDescriptor::from_bytes(raw[i * 16..i * 16 + 16].try_into().unwrap());
                    let is_seg = matches!(d.kind, SglType::Segment | SglType::LastSegment);
                    if is_seg && (i + 1 != n || desc.kind == SglType::LastSegment) {
                        // A segment pointer must be the last entry and may not
                        // follow a Last Segment (§4.4).
                        return Err(Status::SGL_INVALID_LAST.with_dnr());
                    }
                    Self::walk_sgl(bus, d, out, depth + 1)?;
                }
            }
            _ => return Err(Status::SGL_INVALID_TYPE.with_dnr()),
        }
        Ok(())
    }

    fn dma_write(&self, bus: &mut Bus, sqe: &Sqe, data: &[u8]) -> Result<(), Status> {
        let chunks = self.resolve_dptr(bus, sqe, data.len())?;
        let mut off = 0;
        for (addr, len) in chunks {
            if let Some(a) = addr {
                bus.write(BusAddr(a), &data[off..off + len]);
            }
            off += len;
        }
        Ok(())
    }

    fn dma_read(&self, bus: &Bus, sqe: &Sqe, data: &mut [u8]) -> Result<(), Status> {
        let chunks = self.resolve_dptr(bus, sqe, data.len())?;
        let mut off = 0;
        for (addr, len) in chunks {
            match addr {
                Some(a) => bus.read(BusAddr(a), &mut data[off..off + len]),
                None => data[off..off + len].fill(0),
            }
            off += len;
        }
        Ok(())
    }
}

impl DwordRegs for NvmeModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        self.dword(offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.write_reg(cx, offset, value);
    }
}

impl Device for NvmeModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        // Sub-dword writes are not meaningful for this device (NVMe §3.1:
        // registers are accessed as 32- or 64-bit quantities); merging them
        // into the dword is what the shim does.
        self.write_dwords(cx, offset, width, value);
        // React immediately so the host sees effects on the next read.
        self.process_queues(cx);
        self.deliver(cx);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = now.max(self.now);
        self.advance_phase();
        self.process_queues(cx);
        self.deliver(cx);
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        self.cqs
            .values()
            .any(|cq| cq.ien && !cq.is_empty() && self.intms & (1u32 << (cq.vector & 31)) == 0)
    }

    /// CQs with interrupts enabled that hold entries the host has not
    /// consumed, by vector, ignoring `INTMS`.
    fn asserted_vectors(&self) -> Vec<u16> {
        let mut v: Vec<u16> = self
            .cqs
            .values()
            .filter(|cq| cq.ien && !cq.is_empty())
            .map(|cq| cq.vector)
            .collect();
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// Convenience: the status a model returns for an invalid namespace, for
/// tests that assert on it.
#[must_use]
pub fn invalid_ns_status() -> Status {
    Status::INVALID_NS.with_dnr()
}

/// Convenience for tests: a status of the given type and code with DNR set.
#[must_use]
pub fn dnr(sct: StatusCodeType, sc: u8) -> Status {
    Status::new(sct, sc).with_dnr()
}

/// Build an asynchronous event result (for [`NvmeModel::raise_event`]).
#[must_use]
pub fn event(event_type: u8, info: u8, log_page: u8) -> u32 {
    AsyncEvent::to_result(event_type, info, log_page)
}
