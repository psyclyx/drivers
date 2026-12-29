//! # halos-megaraid-sas-model
//!
//! A software MegaRAID SAS controller with the gen2 (2108/0079) MFI
//! register set, implementing [`sim::Device`], written from the MFI
//! definitions in Linux `megaraid_sas.h` (the firmware's side of the
//! protocol), for exercising `halos-megaraid-sas`:
//!
//! * the firmware status word (state, command count, SGE count, IEEE
//!   SGL support) and a configurable boot: a list of states, each lasting
//!   a while or waiting for the host's doorbell (WAIT_HANDSHAKE needs
//!   `MFI_INIT_CLEAR_HANDSHAKE`, BOOT_MESSAGE_PENDING `MFI_INIT_HOTPLUG`,
//!   OPERATIONAL `MFI_INIT_READY`);
//! * the inbound queue port: frames fetched from bus memory, `INIT`
//!   (the reply queue from its queue info), DCMDs (controller info, LD
//!   list query, LD list, PD list query, cache flush, shutdown), LD
//!   read/write, LD and PD SCSI pass-through, abort; 32-bit, 64-bit and
//!   IEEE SGLs;
//! * completions after a configurable latency: `cmd_status` (and
//!   `scsi_status`, `sense_len`, the sense data) written into the frame,
//!   the context posted to the reply queue unless the frame says
//!   `DONT_POST_IN_REPLY_QUEUE`, the producer index advanced, the reply
//!   interrupt raised; `outbound_intr_status` / `outbound_doorbell_clear`
//!   / `outbound_intr_mask` with gen2's bits;
//! * the diagnostic reset (write sequence, `DIAG_WRITE_ENABLE`,
//!   `DIAG_RESET_ADAPTER` held for a configurable time) and
//!   `MFI_STOP_ADP`;
//! * the logical drives and system PDs as [`scsi_model::ScsiModel`]
//!   targets;
//! * QEMU's deviations, behind [`ModelConfig::qemu`]: polled frames are
//!   posted to the reply queue anyway, the producer advances only while
//!   interrupts are unmasked, and a full interrupt mask soft-resets the
//!   firmware (QEMU `hw/scsi/megasas.c`);
//! * faults ([`Inject`]): firmware FAULT, commands that never complete,
//!   a DCMD status, a producer index out of range; [`vanish`](MegasasModel::vanish).
//! * a Fusion mode ([`ModelConfig::fusion`], [`FusionModel`]): the
//!   Thunderbolt/Invader/Ventura/Aero register set (scratch pads 1-3, the
//!   doorbell busy bit, the 7-key diagnostic reset, request descriptors at
//!   `inbound_low_queue_port` (64-bit or two dwords) and atomic ones at
//!   `inbound_single_queue_port`, the reply post host index registers),
//!   IOC INIT through an MFA-posted MFI INIT frame (contiguous reply
//!   queues or an RDPQ array), MPT request frames at
//!   `base + smid * 256` (LD I/O, the system-PD fast path, MFI pass-through
//!   for DCMDs) with IEEE SGLs and chain frames, the RAID context status
//!   written back, and reply descriptors on the queue the request named,
//!   each queue its own MSI-X vector.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::{BusAddr, ByteSource, Instant, Segment};
use megaraid_sas::regs::{
    self, DIAG_WRITE_SEQUENCE, FwState, HostDiag, MFI_G2_OUTBOUND_DOORBELL_CHANGE_INTERRUPT,
    MFI_GEN2_ENABLE_INTERRUPT_MASK, MFI_INIT_CLEAR_HANDSHAKE, MFI_INIT_HOTPLUG, MFI_INIT_READY,
    MFI_REPLY_GEN2_MESSAGE_INTERRUPT, MFI_STOP_ADP,
};
use megaraid_sas::wire::dcmd::{
    self, CTRL_INFO_SIZE, MR_DCMD_CTRL_CACHE_FLUSH, MR_DCMD_CTRL_GET_INFO, MR_DCMD_CTRL_SHUTDOWN,
    MR_DCMD_HIBERNATE_SHUTDOWN, MR_DCMD_LD_GET_LIST, MR_DCMD_LD_LIST_QUERY, MR_DCMD_PD_LIST_QUERY,
    MR_PD_QUERY_TYPE_EXPOSED_TO_HOST, ctrl_off,
};
use megaraid_sas::wire::frame::{FrameKind, cmd, flags, off};
use megaraid_sas::wire::{Dcmd, Header, MfiStatus, QueueInfo, SgeFormat};
use scsi::Status;
use scsi_model::ScsiModel;
use sim::regfile::DwordRegs;
use sim::{Bus, Ctx, Device, Presence, Width};

mod fusion;
pub use fusion::FusionModel;
use fusion::FusionState;

/// One step of the firmware's boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootStep {
    /// The state.
    pub state: FwState,
    /// How long it lasts; states that wait for the host's doorbell
    /// (WAIT_HANDSHAKE, BOOT_MESSAGE_PENDING, OPERATIONAL) last until
    /// it is written, then this long.
    pub lasts: Duration,
}

/// The controller's properties and timing.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// Commands the firmware takes (status bits 0..16).
    pub fw_cmds: u16,
    /// SGEs per command (status bits 16..24).
    pub max_sge: u8,
    /// IEEE SGLs supported (status bit 26); on Fusion the same bit says
    /// MSI-X.
    pub ieee: bool,
    /// The states before READY, in order (empty: READY at power-on).
    pub boot: Vec<BootStep>,
    /// How long `DIAG_RESET_ADAPTER` stays set after a diagnostic reset;
    /// the firmware then boots through [`reset_boot`](Self::reset_boot).
    pub diag_reset_time: Duration,
    /// The states after a diagnostic reset.
    pub reset_boot: Vec<BootStep>,
    /// From frame fetch to completion.
    pub completion_latency: Duration,
    /// Logical drives, target ids `0..`.
    pub lds: u8,
    /// System PDs exposed to the host, device ids `0..`.
    pub pds: u8,
    /// The SCSI target each drive is.
    pub disk: scsi_model::ModelConfig,
    /// `MR_DCMD_LD_LIST_QUERY` implemented (else `INVALID_DCMD`).
    pub ld_list_query: bool,
    /// `MR_DCMD_PD_LIST_QUERY` implemented (else `INVALID_DCMD`).
    pub pd_list_query: bool,
    /// Controller info `disableOnlineCtrlReset`.
    pub ocr_disabled: bool,
    /// Controller info `memory_size` (MB).
    pub memory_size: u16,
    /// Controller info `product_name`.
    pub product: &'static str,
    /// Behave as QEMU's `megasas-gen2` does where it differs.
    pub qemu: bool,
    /// A FAULT status word carries `MFI_RESET_ADAPTER` (the host may
    /// reset out of it).
    pub fault_resettable: bool,
    /// Emulate a Fusion controller instead of gen2 MFI.
    pub fusion: Option<FusionModel>,
}

impl Default for ModelConfig {
    /// QEMU's `megasas-gen2` defaults (1008 commands, 80 SGEs, IEEE SGLs
    /// with MSI-X present), READY at power-on, one LD, no PDs, 50 µs
    /// completions, QEMU's deviations off.
    fn default() -> Self {
        let disk = scsi_model::ModelConfig {
            power_on_unit_attention: false,
            ..scsi_model::ModelConfig::default()
        };
        Self {
            fw_cmds: 1008,
            max_sge: 80,
            ieee: true,
            boot: Vec::new(),
            diag_reset_time: Duration::from_secs(2),
            reset_boot: vec![BootStep {
                state: FwState::FwInit,
                lasts: Duration::from_millis(100),
            }],
            completion_latency: Duration::from_micros(50),
            lds: 1,
            pds: 0,
            disk,
            ld_list_query: true,
            pd_list_query: true,
            ocr_disabled: false,
            memory_size: 512,
            product: "PURE MegaRAID SAS model",
            qemu: false,
            fault_resettable: true,
            fusion: None,
        }
    }
}

impl ModelConfig {
    /// A Fusion controller of `model`'s generation, otherwise the defaults
    /// (MSI-X advertised in status bit 26).
    #[must_use]
    pub fn fusion(model: FusionModel) -> Self {
        Self {
            fusion: Some(model),
            ..Self::default()
        }
    }
}

/// A fault the test makes happen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inject {
    /// The firmware faults with `code` (raises the state change interrupt).
    Fault {
        /// `MFI_STATE_FAULT_CODE`.
        code: u16,
    },
    /// Frames are fetched but never completed until a reset.
    Hang,
    /// The next DCMD with `opcode` completes with `status`.
    DcmdStatus {
        /// The DCMD.
        opcode: u32,
        /// Its status.
        status: MfiStatus,
    },
    /// The producer index in host memory is overwritten with this (MFI).
    Producer(u32),
    /// A reply descriptor for `smid` is posted on Fusion reply queue
    /// `msix` now (a stale or duplicate completion).
    Reply {
        /// The reply queue.
        msix: u8,
        /// The SMID.
        smid: u16,
    },
}

/// What the firmware executed, for tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Executed {
    /// The MFI frame's `cmd` (Fusion: also for DCMD pass-through and the
    /// INIT frame); for a Fusion SCSI request, its MPT `Function`.
    pub cmd: u8,
    /// Fusion: the request descriptor's type (`RequestFlags >> 1`), its
    /// reply queue and SMID; `None` on MFI.
    pub desc: Option<(u8, u8, u16)>,
    /// The DCMD opcode, for DCMDs.
    pub opcode: Option<u32>,
    /// The context.
    pub context: u32,
    /// The frame count the post carried.
    pub frames: u8,
    /// The SCSI target and CDB opcode for a SCSI command.
    pub scsi: Option<(bool, u8, u8)>,
    /// The status it completed with.
    pub status: MfiStatus,
}

#[derive(Debug, Clone, Copy)]
struct Pending {
    at: Instant,
    frame: u64,
    context: u32,
    post: bool,
    status: MfiStatus,
    scsi_status: u8,
    sense_len: u8,
    /// Fusion: where the reply goes, and the MPT frame whose RAID context
    /// takes the status (`None`: an MFI frame at `frame` does).
    fusion: Option<fusion::Done>,
}

#[derive(Debug, Clone, Copy)]
struct Reply {
    entries: u32,
    base: u64,
    producer: u64,
    consumer: u64,
    head: u32,
}

/// The model. See the [crate docs](crate).
pub struct MegasasModel {
    cfg: ModelConfig,
    presence: Presence,
    state: FwState,
    fault_code: u16,
    boot: VecDeque<BootStep>,
    state_until: Option<Instant>,
    waiting_doorbell: bool,
    intr_mask: u32,
    intr_status: u32,
    reply: Option<Reply>,
    pending: VecDeque<Pending>,
    hang: bool,
    killed: bool,
    dcmd_status: Option<(u32, MfiStatus)>,
    diag: HostDiag,
    seq: usize,
    reset_until: Option<Instant>,
    lds: Vec<ScsiModel>,
    pds: Vec<ScsiModel>,
    executed: Vec<Executed>,
    flushes: u32,
    shutdowns: u32,
    overflows: u32,
    now: Instant,
    fstate: FusionState,
}

impl MegasasModel {
    /// A controller as `cfg` describes, powered on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let lds = (0..cfg.lds).map(|_| ScsiModel::new(cfg.disk)).collect();
        let pds = (0..cfg.pds).map(|_| ScsiModel::new(cfg.disk)).collect();
        let mut m = Self {
            presence: Presence::new(regs::REG_WINDOW),
            state: FwState::Ready,
            fault_code: 0,
            boot: VecDeque::new(),
            state_until: None,
            waiting_doorbell: false,
            intr_mask: 0xffff_ffff,
            intr_status: 0,
            reply: None,
            pending: VecDeque::new(),
            hang: false,
            killed: false,
            dcmd_status: None,
            diag: HostDiag(0),
            seq: 0,
            reset_until: None,
            lds,
            pds,
            executed: Vec::new(),
            flushes: 0,
            shutdowns: 0,
            overflows: 0,
            now: Instant::ZERO,
            fstate: FusionState::default(),
            cfg,
        };
        let boot = m.cfg.boot.clone();
        m.start_boot(&boot, Instant::ZERO);
        m
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The firmware state.
    #[must_use]
    pub fn state(&self) -> FwState {
        self.state
    }
    /// Every frame executed so far.
    #[must_use]
    pub fn executed(&self) -> &[Executed] {
        &self.executed
    }
    /// Logical drive `t`'s target.
    #[must_use]
    pub fn ld(&self, t: u8) -> &ScsiModel {
        &self.lds[usize::from(t)]
    }
    /// System PD `t`'s target.
    #[must_use]
    pub fn pd(&self, t: u8) -> &ScsiModel {
        &self.pds[usize::from(t)]
    }
    /// Logical drive `t`'s target, mutably.
    pub fn ld_mut(&mut self, t: u8) -> &mut ScsiModel {
        &mut self.lds[usize::from(t)]
    }
    /// Commands fetched and not yet completed.
    #[must_use]
    pub fn pending(&self) -> usize {
        self.pending.len()
    }
    /// The reply queue the firmware was given, if any (entries, base).
    #[must_use]
    pub fn reply_queue(&self) -> Option<(u32, BusAddr)> {
        self.reply.map(|r| (r.entries, BusAddr(r.base)))
    }
    /// `MFI_STOP_ADP` was written.
    #[must_use]
    pub fn killed(&self) -> bool {
        self.killed
    }
    /// Cache flushes and shutdowns received.
    #[must_use]
    pub fn flushes_and_shutdowns(&self) -> (u32, u32) {
        (self.flushes, self.shutdowns)
    }
    /// Completions posted onto a full reply queue (the host consumed too
    /// little; never happens with a correct driver).
    #[must_use]
    pub fn reply_overflows(&self) -> u32 {
        self.overflows
    }
    /// Interrupts unmasked?
    #[must_use]
    pub fn interrupts_enabled(&self) -> bool {
        if self.cfg.fusion.is_some() {
            return self.intr_mask & regs::MFI_FUSION_ENABLE_INTERRUPT_MASK
                != regs::MFI_FUSION_ENABLE_INTERRUPT_MASK;
        }
        self.intr_mask & MFI_GEN2_ENABLE_INTERRUPT_MASK != MFI_GEN2_ENABLE_INTERRUPT_MASK
    }

    /// Make a fault happen.
    pub fn inject(&mut self, cx: &mut Ctx, f: Inject) {
        match f {
            Inject::Fault { code } => {
                self.state = FwState::Fault;
                self.fault_code = code;
                self.state_until = None;
                if self.cfg.fusion.is_none() {
                    self.intr_status |= MFI_G2_OUTBOUND_DOORBELL_CHANGE_INTERRUPT;
                }
            }
            Inject::Hang => self.hang = true,
            Inject::DcmdStatus { opcode, status } => self.dcmd_status = Some((opcode, status)),
            Inject::Producer(p) => {
                if let Some(r) = self.reply {
                    cx.write_u32_le(BusAddr(r.producer), p);
                }
            }
            Inject::Reply { msix, smid } => self.post_reply(cx, msix, smid),
        }
    }

    /// Leave the bus: every register read is all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    fn start_boot(&mut self, steps: &[BootStep], now: Instant) {
        self.boot = steps.iter().copied().collect();
        self.next_boot_state(now);
    }

    fn next_boot_state(&mut self, now: Instant) {
        if let Some(step) = self.boot.pop_front() {
            self.state = step.state;
            self.waiting_doorbell = matches!(
                step.state,
                FwState::WaitHandshake | FwState::BootMessagePending | FwState::Operational
            );
            self.state_until = if self.waiting_doorbell {
                None
            } else {
                Some(now + step.lasts)
            };
            if self.waiting_doorbell {
                // The duration applies after the doorbell.
                self.boot.push_front(BootStep {
                    state: step.state,
                    lasts: step.lasts,
                });
            }
        } else {
            self.state = FwState::Ready;
            self.state_until = None;
            self.waiting_doorbell = false;
        }
    }

    fn status_word(&self) -> u32 {
        let nib = u32::from(self.state.nibble()) << 28;
        if self.state == FwState::Fault {
            let reset = if self.cfg.fault_resettable {
                regs::MFI_RESET_ADAPTER
            } else {
                0
            };
            return nib | (u32::from(self.fault_code) & 0xfff) << 16 | reset;
        }
        nib | if self.cfg.ieee { 1 << 26 } else { 0 }
            | u32::from(self.cfg.max_sge) << 16
            | u32::from(self.cfg.fw_cmds)
    }

    /// Back to READY with nothing set up (QEMU `megasas_soft_reset()`,
    /// `MFI_INIT_READY`).
    fn soft_reset(&mut self) {
        self.reply = None;
        self.fstate.forget();
        self.pending.clear();
        self.hang = false;
        self.intr_status = 0;
        if self.state != FwState::Fault {
            self.state = FwState::Ready;
            self.state_until = None;
            self.boot.clear();
            self.waiting_doorbell = false;
        }
    }

    fn doorbell(&mut self, v: u32) {
        if v & MFI_STOP_ADP != 0 {
            self.killed = true;
            self.pending.clear();
            return;
        }
        match self.state {
            FwState::WaitHandshake if v & MFI_INIT_CLEAR_HANDSHAKE != 0 => self.doorbell_done(),
            FwState::BootMessagePending if v & MFI_INIT_HOTPLUG != 0 => self.doorbell_done(),
            FwState::Operational if v & MFI_INIT_READY != 0 => {
                if self.boot.is_empty() {
                    self.soft_reset();
                } else {
                    self.doorbell_done();
                }
            }
            _ => {}
        }
    }

    fn doorbell_done(&mut self) {
        if self.waiting_doorbell
            && let Some(step) = self.boot.pop_front()
        {
            self.waiting_doorbell = false;
            self.state_until = Some(self.now + step.lasts);
        }
    }

    fn intr_mask_write(&mut self, v: u32) {
        self.intr_mask = v;
        if self.cfg.qemu && v == 0xffff_ffff {
            // QEMU: masking every interrupt soft-resets the firmware.
            self.soft_reset();
        }
    }

    fn diag_seq(&mut self, v: u32) {
        let keys: &[u32] = if self.cfg.fusion.is_some() {
            &regs::MPI2_WRITE_SEQUENCE
        } else {
            &DIAG_WRITE_SEQUENCE
        };
        if keys.get(self.seq) == Some(&v) {
            self.seq += 1;
            if self.seq == keys.len() {
                self.diag = self.diag.with(HostDiag::WRITE_ENABLE, 1);
                self.seq = 0;
            }
        } else {
            self.seq = usize::from(v == keys[0]);
        }
    }

    fn diag_write(&mut self, v: u32) {
        if self.diag.is_set(HostDiag::WRITE_ENABLE) && HostDiag(v).is_set(HostDiag::RESET_ADAPTER) {
            self.diag = HostDiag(0).with(HostDiag::RESET_ADAPTER, 1);
            self.reply = None;
            self.fstate.forget();
            self.pending.clear();
            self.hang = false;
            self.killed = false;
            self.intr_status = 0;
            self.intr_mask = 0xffff_ffff;
            self.state = FwState::Undefined;
            self.state_until = None;
            self.reset_until = Some(self.now + self.cfg.diag_reset_time);
        }
    }

    fn advance(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        self.now = now.max(self.now);
        if let Some(t) = self.reset_until
            && now >= t
        {
            self.reset_until = None;
            self.diag = HostDiag(0);
            let steps = self.cfg.reset_boot.clone();
            self.start_boot(&steps, t);
        }
        while let Some(t) = self.state_until
            && now >= t
            && self.state != FwState::Fault
        {
            self.next_boot_state(t);
        }
        while let Some(p) = self.pending.front().copied() {
            if p.at > now || self.hang {
                break;
            }
            self.pending.pop_front();
            self.complete(cx, p);
        }
    }

    fn next_wake(&self) -> Option<Instant> {
        let mut w: Option<Instant> = None;
        let mut take = |t: Instant| w = Some(w.map_or(t, |x: Instant| x.min(t)));
        if let Some(t) = self.reset_until {
            take(t);
        }
        if let Some(t) = self.state_until {
            take(t);
        }
        if !self.hang
            && let Some(p) = self.pending.front()
        {
            take(p.at);
        }
        w
    }

    fn complete(&mut self, bus: &mut Bus, p: Pending) {
        if let Some(d) = p.fusion {
            self.complete_fusion(bus, &p, d);
            return;
        }
        bus.write(
            BusAddr(p.frame + off::CMD_STATUS as u64),
            &[p.status.0, p.scsi_status],
        );
        bus.write(BusAddr(p.frame + off::SENSE_LEN as u64), &[p.sense_len]);
        if !p.post {
            return;
        }
        let Some(mut r) = self.reply else { return };
        bus.write_u32_le(BusAddr(r.base + u64::from(r.head) * 4), p.context);
        if self.cfg.qemu && !self.interrupts_enabled() {
            // QEMU writes the entry but advances only with interrupts on.
            return;
        }
        r.head = (r.head + 1) % r.entries;
        if bus.read_u32_le(BusAddr(r.consumer)) == r.head {
            // The host has not consumed enough: the queue overflowed.
            self.overflows += 1;
        }
        bus.write_u32_le(BusAddr(r.producer), r.head);
        self.reply = Some(r);
        self.intr_status |= MFI_REPLY_GEN2_MESSAGE_INTERRUPT;
    }

    fn post(&mut self, bus: &mut Bus, val: u32) {
        let frame = u64::from(val & !0xf);
        let frames = ((val >> 1) & 7) as u8 + 1;
        if self.killed || self.state == FwState::Fault || self.reset_until.is_some() {
            return;
        }
        let mut hb = [0u8; 64];
        bus.read(BusAddr(frame), &mut hb);
        let h = Header::parse(&hb[..]);
        let mut scsi = (0u8, 0u8);
        let mut opcode = None;
        let status = match h.cmd {
            cmd::INIT => self.exec_init(bus, &hb),
            cmd::DCMD if self.state == FwState::Operational => {
                let d = Dcmd::parse(&hb[..]);
                opcode = Some(d.opcode);
                self.exec_dcmd(bus, &d)
            }
            cmd::LD_READ | cmd::LD_WRITE | cmd::LD_SCSI_IO | cmd::PD_SCSI_IO
                if self.state == FwState::Operational =>
            {
                let (st, s, n) = self.exec_scsi(bus, frame, &h);
                scsi = (s, n);
                st
            }
            cmd::ABORT if self.state == FwState::Operational => {
                let ctx = hb[..].u32_at(off::W18);
                let before = self.pending.len();
                self.pending.retain(|p| p.context != ctx);
                if self.pending.len() < before {
                    MfiStatus::OK
                } else {
                    MfiStatus::ABORT_NOT_POSSIBLE
                }
            }
            cmd::DCMD
            | cmd::LD_READ
            | cmd::LD_WRITE
            | cmd::LD_SCSI_IO
            | cmd::PD_SCSI_IO
            | cmd::ABORT => {
                MfiStatus(0x32) // MFI_STAT_WRONG_STATE
            }
            _ => MfiStatus::INVALID_CMD,
        };
        self.executed.push(Executed {
            cmd: h.cmd,
            desc: None,
            opcode,
            context: h.context,
            frames,
            scsi: None,
            status,
        });
        let dont_post = h.flags & flags::DONT_POST_IN_REPLY_QUEUE != 0;
        self.pending.push_back(Pending {
            at: self.now + self.cfg.completion_latency,
            frame,
            context: h.context,
            post: !dont_post || self.cfg.qemu,
            status,
            scsi_status: scsi.0,
            sense_len: scsi.1,
            fusion: None,
        });
    }

    fn exec_init(&mut self, bus: &mut Bus, hb: &[u8]) -> MfiStatus {
        if self.state == FwState::Operational && self.reply.is_some() {
            return MfiStatus::OK;
        }
        if self.state != FwState::Ready {
            return MfiStatus(0x32);
        }
        let at = u64::from(hb.u32_at(off::W18)) | u64::from(hb.u32_at(off::W1C)) << 32;
        let mut qb = [0u8; QueueInfo::SIZE];
        bus.read(BusAddr(at), &mut qb);
        let q = QueueInfo::parse(&qb[..], 0);
        if q.reply_queue_entries == 0 || q.reply_queue_entries > u32::from(self.cfg.fw_cmds) {
            return MfiStatus::INVALID_PARAMETER;
        }
        let head = bus.read_u32_le(BusAddr(q.producer)) % q.reply_queue_entries;
        self.reply = Some(Reply {
            entries: q.reply_queue_entries,
            base: q.reply_queue,
            producer: q.producer,
            consumer: q.consumer,
            head,
        });
        self.state = FwState::Operational;
        MfiStatus::OK
    }

    fn exec_dcmd(&mut self, bus: &mut Bus, d: &Dcmd) -> MfiStatus {
        if let Some((op, st)) = self.dcmd_status
            && op == d.opcode
        {
            self.dcmd_status = None;
            return st;
        }
        let data = d.data.unwrap_or(Segment::new(BusAddr(0), 0));
        let len = data.len as usize;
        match d.opcode {
            MR_DCMD_CTRL_GET_INFO => {
                if len < 0x800 {
                    return MfiStatus::INVALID_PARAMETER;
                }
                let mut b = vec![0u8; CTRL_INFO_SIZE];
                b[0..2].copy_from_slice(&0x1000u16.to_le_bytes());
                b[2..4].copy_from_slice(&0x0079u16.to_le_bytes());
                b[ctrl_off::MAX_LDS] = 64;
                let p = self.cfg.product.as_bytes();
                b[ctrl_off::PRODUCT_NAME..ctrl_off::PRODUCT_NAME + p.len().min(79)]
                    .copy_from_slice(&p[..p.len().min(79)]);
                b[ctrl_off::SERIAL_NO..ctrl_off::SERIAL_NO + 8].copy_from_slice(b"MODEL001");
                put16(&mut b, ctrl_off::MAX_CONCURRENT_CMDS, self.cfg.fw_cmds);
                put16(&mut b, ctrl_off::MAX_SGE_COUNT, u16::from(self.cfg.max_sge));
                b[ctrl_off::MAX_REQUEST_SIZE..ctrl_off::MAX_REQUEST_SIZE + 4]
                    .copy_from_slice(&1024u32.to_le_bytes());
                put16(&mut b, ctrl_off::LD_PRESENT_COUNT, u16::from(self.cfg.lds));
                put16(&mut b, ctrl_off::PD_PRESENT_COUNT, u16::from(self.cfg.pds));
                put16(&mut b, ctrl_off::MEMORY_SIZE, self.cfg.memory_size);
                put16(&mut b, ctrl_off::MAX_STRIPS_PER_IO, 42);
                b[ctrl_off::STRIPE_SZ_MIN] = 3;
                if self.cfg.ocr_disabled {
                    b[ctrl_off::ON_OFF_PROPERTIES + 1] |= 0x04;
                }
                b[ctrl_off::PACKAGE_VERSION..ctrl_off::PACKAGE_VERSION + 4]
                    .copy_from_slice(b"1.00");
                write_out(bus, data, &b[..len.min(CTRL_INFO_SIZE)]);
                MfiStatus::OK
            }
            MR_DCMD_LD_LIST_QUERY if self.cfg.ld_list_query => {
                if len < 12 {
                    return MfiStatus::INVALID_PARAMETER;
                }
                let n = usize::from(self.cfg.lds).min(len - 11);
                let mut b = vec![0u8; 11 + n];
                b[0..4].copy_from_slice(&((11 + n) as u32).to_le_bytes());
                b[4..8].copy_from_slice(&(n as u32).to_le_bytes());
                for i in 0..n {
                    b[11 + i] = i as u8;
                }
                write_out(bus, data, &b);
                MfiStatus::OK
            }
            MR_DCMD_LD_GET_LIST => {
                let n = usize::from(self.cfg.lds).min(len.saturating_sub(8) / 16);
                let mut b = vec![0u8; 8 + n * 16];
                b[0..4].copy_from_slice(&(n as u32).to_le_bytes());
                for (i, ld) in self.lds.iter().take(n).enumerate() {
                    let e = 8 + i * 16;
                    b[e] = i as u8;
                    b[e + 4] = 3; // MR_LD_STATE_OPTIMAL
                    let size = ld.store(0).len() as u64 / 512;
                    b[e + 8..e + 16].copy_from_slice(&size.to_le_bytes());
                }
                write_out(bus, data, &b);
                MfiStatus::OK
            }
            MR_DCMD_PD_LIST_QUERY if self.cfg.pd_list_query => {
                let exposed = d.mbox[0] == MR_PD_QUERY_TYPE_EXPOSED_TO_HOST || d.mbox[0] == 0;
                let n = if exposed {
                    usize::from(self.cfg.pds)
                } else {
                    0
                };
                let n = n.min(len.saturating_sub(8) / dcmd::PD_ADDRESS_SIZE);
                let mut b = vec![0u8; 8 + n * dcmd::PD_ADDRESS_SIZE];
                let size = b.len() as u32;
                b[0..4].copy_from_slice(&size.to_le_bytes());
                b[4..8].copy_from_slice(&(n as u32).to_le_bytes());
                for i in 0..n {
                    let e = 8 + i * dcmd::PD_ADDRESS_SIZE;
                    b[e..e + 2].copy_from_slice(&(i as u16).to_le_bytes());
                    b[e + 2..e + 4].copy_from_slice(&0xffffu16.to_le_bytes());
                    b[e + 6] = 0; // TYPE_DISK
                    b[e + 8..e + 16]
                        .copy_from_slice(&(0x5000_0000_0000_0000u64 + i as u64).to_le_bytes());
                }
                write_out(bus, data, &b);
                MfiStatus::OK
            }
            MR_DCMD_CTRL_CACHE_FLUSH => {
                self.flushes += 1;
                MfiStatus::OK
            }
            MR_DCMD_CTRL_SHUTDOWN | MR_DCMD_HIBERNATE_SHUTDOWN => {
                self.shutdowns += 1;
                MfiStatus::OK
            }
            _ => MfiStatus::INVALID_DCMD,
        }
    }

    /// Returns (status, scsi_status, sense bytes written).
    fn exec_scsi(&mut self, bus: &mut Bus, frame: u64, h: &Header) -> (MfiStatus, u8, u8) {
        let mut fb = [0u8; megaraid_sas::wire::frame::MFI_FRAME_BYTES];
        bus.read(BusAddr(frame), &mut fb);
        let fb = &fb[..];
        let (target, lun, cdb, kind): (_, _, Vec<u8>, _) = match h.cmd {
            cmd::LD_READ | cmd::LD_WRITE => {
                let lba = u64::from(fb.u32_at(off::W20)) | u64::from(fb.u32_at(off::W24)) << 32;
                let n = h.data_xfer_len;
                let mut c = vec![if h.cmd == cmd::LD_WRITE { 0x8a } else { 0x88 }; 1];
                c.push(0);
                c.extend_from_slice(&lba.to_be_bytes());
                c.extend_from_slice(&n.to_be_bytes());
                c.extend_from_slice(&[0, 0]);
                (h.target_id, 0u8, c, FrameKind::Io)
            }
            _ => {
                let n = usize::from(h.cdb_len.min(16));
                (
                    h.target_id,
                    h.lun,
                    fb[off::W20..off::W20 + n].to_vec(),
                    FrameKind::Pthru,
                )
            }
        };
        let disks = if h.cmd == cmd::PD_SCSI_IO {
            &mut self.pds
        } else {
            if lun != 0 {
                return (MfiStatus::DEVICE_NOT_FOUND, 0, 0);
            }
            &mut self.lds
        };
        let Some(disk) = disks.get_mut(usize::from(target)) else {
            return (MfiStatus::DEVICE_NOT_FOUND, 0, 0);
        };
        let fmt = SgeFormat::from_flags(h.flags);
        let segs: Vec<Segment> = (0..usize::from(h.sge_count))
            .map(|i| fmt.decode(fb, kind.sgl_offset(), i))
            .collect();
        let write = h.flags & flags::DIR_BOTH == flags::DIR_WRITE;
        let out = if write {
            let want = disk.data_out_len(&cdb);
            let mut d = vec![0u8; want];
            gather(bus, &segs, &mut d);
            d
        } else {
            Vec::new()
        };
        let Some(rsp) = disk.execute(u64::from(lun), &cdb, &out) else {
            return (MfiStatus::DEVICE_NOT_FOUND, 0, 0);
        };
        if !write {
            scatter(bus, &segs, &rsp.data);
        }
        match rsp.status {
            Status::Good => (MfiStatus::OK, 0, 0),
            st => {
                let mut sense_len = 0u8;
                if !rsp.sense.is_empty() {
                    let lo = u64::from(fb.u32_at(off::W18));
                    let hi = if kind == FrameKind::Pthru {
                        u64::from(fb.u32_at(off::W1C))
                    } else {
                        0
                    };
                    let n = rsp.sense.len().min(usize::from(h.sense_len));
                    bus.write(BusAddr(lo | hi << 32), &rsp.sense[..n]);
                    sense_len = n as u8;
                }
                (MfiStatus::SCSI_DONE_WITH_ERROR, st.raw(), sense_len)
            }
        }
    }

    fn read_reg(&mut self, off: usize) -> u32 {
        if self.cfg.fusion.is_some() {
            return self.read_fusion(off);
        }
        match off {
            o if o == regs::OUTBOUND_SCRATCH_PAD_0.offset || o == regs::OUTBOUND_MSG_0.offset => {
                self.status_word()
            }
            o if o == regs::OUTBOUND_INTR_STATUS.offset => self.intr_status,
            o if o == regs::OUTBOUND_INTR_MASK.offset => self.intr_mask,
            o if o == regs::HOST_DIAG.offset => self.diag.raw(),
            _ => 0,
        }
    }

    fn write_reg(&mut self, bus: &mut Bus, off: usize, v: u32) {
        if self.cfg.fusion.is_some() {
            self.write_fusion(bus, off, v);
            return;
        }
        match off {
            o if o == regs::INBOUND_DOORBELL.offset => self.doorbell(v),
            o if o == regs::OUTBOUND_INTR_MASK.offset => self.intr_mask_write(v),
            o if o == regs::OUTBOUND_DOORBELL_CLEAR.offset => self.intr_status &= !v,
            o if o == regs::INBOUND_QUEUE_PORT.offset => self.post(bus, v),
            o if o == regs::SEQ_OFFSET.offset => self.diag_seq(v),
            o if o == regs::HOST_DIAG.offset => self.diag_write(v),
            _ => {}
        }
    }
}

fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}

fn write_out(bus: &mut Bus, seg: Segment, data: &[u8]) {
    let n = data.len().min(seg.len as usize);
    if n > 0 {
        bus.write(seg.addr, &data[..n]);
    }
}

fn gather(bus: &Bus, segs: &[Segment], out: &mut [u8]) {
    let mut at = 0;
    for s in segs {
        let n = (s.len as usize).min(out.len() - at);
        bus.read(s.addr, &mut out[at..at + n]);
        at += n;
        if at == out.len() {
            break;
        }
    }
}

fn scatter(bus: &mut Bus, segs: &[Segment], data: &[u8]) {
    let mut at = 0;
    for s in segs {
        let n = (s.len as usize).min(data.len() - at);
        bus.write(s.addr, &data[at..at + n]);
        at += n;
        if at == data.len() {
            break;
        }
    }
}

impl DwordRegs for MegasasModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        self.advance(cx);
        self.read_reg(offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.advance(cx);
        self.write_reg(cx, offset, value);
    }
}

impl Device for MegasasModel {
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
        self.write_dwords(cx, offset, width, value);
        if let Some(t) = self.next_wake() {
            cx.wake_at(t);
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx);
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        if !self.presence.is_present() {
            return false;
        }
        if self.cfg.fusion.is_some() {
            return self.interrupts_enabled() && self.fstate.any_pending();
        }
        self.intr_status & !self.intr_mask & MFI_GEN2_ENABLE_INTERRUPT_MASK != 0
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        if self.cfg.fusion.is_none() {
            return if self.irq_asserted() {
                vec![0]
            } else {
                Vec::new()
            };
        }
        if !self.presence.is_present() || !self.interrupts_enabled() {
            return Vec::new();
        }
        self.fstate.pending_vectors()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_word_and_boot() {
        let cfg = ModelConfig {
            boot: vec![
                BootStep {
                    state: FwState::FwInit,
                    lasts: Duration::from_millis(100),
                },
                BootStep {
                    state: FwState::WaitHandshake,
                    lasts: Duration::from_millis(10),
                },
            ],
            ..ModelConfig::default()
        };
        let mut m = MegasasModel::new(cfg);
        let mut cx = Ctx::new(BusAddr(0));
        assert_eq!(
            m.read_dword(&mut cx, regs::OUTBOUND_SCRATCH_PAD_0.offset) >> 28,
            4
        );
        m.tick(cx.at(Instant::ZERO + Duration::from_millis(100)));
        assert_eq!(m.state(), FwState::WaitHandshake);
        m.write_dword(
            &mut cx,
            regs::INBOUND_DOORBELL.offset,
            MFI_INIT_CLEAR_HANDSHAKE,
        );
        m.tick(cx.at(Instant::ZERO + Duration::from_millis(200)));
        assert_eq!(m.state(), FwState::Ready);
        let s = m.read_dword(&mut cx, regs::OUTBOUND_SCRATCH_PAD_0.offset);
        assert_eq!(s & 0xffff, 1008);
        assert_eq!((s >> 16) & 0xff, 80);
    }
}
