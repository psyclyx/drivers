//! # halos-mpt3sas-model
//!
//! A software MPT Fusion SAS IOC with the MPI 2.x system interface,
//! implementing [`sim::Device`], written from the MPI 2 definitions in
//! Linux `mpi/mpi2*.h` (the firmware's side of the protocol), for
//! exercising `halos-mpt3sas`:
//!
//! * the IOC state machine in the doorbell (RESET → READY after a boot
//!   time, OPERATIONAL after IOC Init, FAULT and COREDUMP on injection);
//! * the doorbell handshake, word by word as an IOC runs it: the
//!   function write raises `IOC2SYS_DB_STATUS` and sets
//!   `MPI2_DOORBELL_USED`, each host doorbell write holds
//!   `SYS2IOC_DB_STATUS` for a configurable latency, each reply word is
//!   presented with the interrupt and replaced when the host clears it,
//!   and a last interrupt ends it; IOC Facts, Port Facts and IOC Init go
//!   through it;
//! * the message unit reset doorbell function and the diagnostic reset
//!   (write sequence keys, `DIAG_WRITE_ENABLE`, `RESET_ADAPTER` held for a
//!   configurable time, `HOLD_IOC_RESET`, an optional HCB boot);
//! * request descriptors (a 64-bit store, or the two halves with the
//!   high one posting) naming request frames by SMID; the reply free
//!   queue (frames taken while the IOC's index trails `ReplyFreeHostIndex`)
//!   and the reply descriptor post queues, one per MSI-X vector, with the
//!   plain or supplemental `ReplyPostHostIndex` registers;
//! * SCSI IO with MPI or IEEE SGLs (chains followed through bus memory)
//!   executed by [`scsi_model::ScsiModel`] end devices, success
//!   descriptors or SCSI IO error replies with autosense; config pages
//!   (IOC Page 8, SAS IO Unit Page 0, SAS Device Page 0); event
//!   notification with masks, port enable with discovery and SAS topology
//!   change list events, event acks; task management (abort task, LUN and
//!   target reset) of requests it holds;
//! * faults ([`Inject`]) and hot-plug ([`Mpt3sasModel::add_device`],
//!   [`Mpt3sasModel::remove_device`]); [`vanish`](Mpt3sasModel::vanish).

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::{BusAddr, Instant, Segment};
use mpi2::desc::{ReplyDescriptor, RequestDescriptor, UNUSED};
use mpi2::function;
use mpi2::ioc_init::{IocInit, RDPQ_DEPTH_MIN};
use mpt3sas::quirks::MpiVersion;
use mpt3sas::regs::{
    self, HostDiagnostic, HostInterruptMask, HostInterruptStatus, IocState, MPI2_DOORBELL_USED,
    WRITE_SEQUENCE_KEYS,
};
use mpt3sas::wire::IocStatus;
use mpt3sas::wire::config::{
    self as cfgw, ConfigReply, ConfigRequest, IocPage8, Page, PageHeader, SasDevicePage0,
    SasIoUnit0Phy, action, device_info,
};
use mpt3sas::wire::event::{
    self as ev, DISC_RC_COMPLETED, DISC_RC_STARTED, Discovery, EVENT_DATA, EventReply, ExpStatus,
    MAX_TOPO_ENTRIES, TopoPhy, TopologyChangeList, code,
};
use mpt3sas::wire::ioc::{self, IocFacts, PortFacts, default_reply};
use mpt3sas::wire::scsi_io::{
    RSP_TM_COMPLETE, ScsiIo, ScsiIoReply, TaskMgmt, TaskMgmtReply, TaskType, state,
};
use mpt3sas::wire::sgl::{self, SgeFormat};
use scsi::{Direction, Status};
use scsi_model::ScsiModel;
use sim::regfile::DwordRegs;
use sim::{Bus, Ctx, Device, Presence, Width};

/// One SAS end device behind the IOC.
#[derive(Debug, Clone)]
pub struct DeviceConfig {
    /// Its device handle.
    pub handle: u16,
    /// Its SAS address.
    pub sas_address: u64,
    /// The HBA phy it is attached to.
    pub phy: u8,
    /// A SATA device (else SSP).
    pub sata: bool,
    /// The SCSI target it is.
    pub disk: scsi_model::ModelConfig,
}

impl DeviceConfig {
    /// An SSP disk on `phy` with handle `handle`.
    #[must_use]
    pub fn ssp(handle: u16, phy: u8) -> Self {
        Self {
            handle,
            sas_address: 0x5000_c500_0000_0000 | u64::from(handle),
            phy,
            sata: false,
            disk: scsi_model::ModelConfig {
                power_on_unit_attention: false,
                ..scsi_model::ModelConfig::default()
            },
        }
    }
}

/// The IOC's properties and timing.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// The MPI version class (SGL format, `MsgVersion`).
    pub version: MpiVersion,
    /// The IOC Facts it reports (`msg_version` follows `version`).
    pub facts: IocFacts,
    /// The state at power-on: RESET (then READY after `boot`) or READY.
    pub start: IocState,
    /// From RESET to READY.
    pub boot: Duration,
    /// How long `RESET_ADAPTER` stays set after a diagnostic reset.
    pub diag_reset_time: Duration,
    /// A diagnostic reset boots from the HCB (`MPI2_DIAG_HCB_MODE`).
    pub hcb_mode: bool,
    /// From a message unit reset to READY.
    pub mur_time: Duration,
    /// How long each host doorbell write stays unread
    /// (`SYS2IOC_DB_STATUS`).
    pub doorbell_latency: Duration,
    /// From a request's post to its reply.
    pub completion_latency: Duration,
    /// How long port enable's discovery takes.
    pub port_enable_time: Duration,
    /// SAS phys of the HBA.
    pub num_phys: u8,
    /// End devices.
    pub devices: Vec<DeviceConfig>,
    /// IOC Page 8 `Flags`.
    pub ioc_page8_flags: u16,
    /// Topology events ask for an Event Ack.
    pub events_need_ack: bool,
}

impl ModelConfig {
    /// Facts an MPI `version` IOC reports.
    #[must_use]
    pub fn facts_for(version: MpiVersion) -> IocFacts {
        IocFacts {
            msg_version: version.msg_version(),
            header_version: ioc::MPI2_HEADER_VERSION,
            who_init: 0,
            number_of_ports: 1,
            max_msix_vectors: 16,
            request_credit: 1000,
            product_id: 0x2213,
            ioc_capabilities: ioc::capability::EVENT_REPLAY
                | ioc::capability::MSI_X_INDEX
                | ioc::capability::TLR,
            fw_version: 0x1000_0000,
            ioc_request_frame_size: 32,
            ioc_max_chain_segment_size: if version == MpiVersion::Mpi2 { 0 } else { 8 },
            max_initiators: 32,
            max_targets: 1024,
            max_sas_expanders: 8,
            max_enclosures: 8,
            protocol_flags: ioc::PROTOCOL_SCSI_INITIATOR,
            high_priority_credit: 100,
            max_reply_descriptor_post_queue_depth: 0x4000,
            reply_frame_size: 32,
            max_chain_depth: 128,
            max_dev_handle: 0x200,
            min_dev_handle: 0,
            ..IocFacts::default()
        }
    }
}

impl Default for ModelConfig {
    /// A SAS3008-like MPI 2.5 IOC starting in RESET (READY after 10 ms),
    /// eight phys with SSP disks on phys 0 and 1 (handles 9 and 10), 20 µs
    /// completions.
    fn default() -> Self {
        Self {
            version: MpiVersion::Mpi25,
            facts: Self::facts_for(MpiVersion::Mpi25),
            start: IocState::Reset,
            boot: Duration::from_millis(10),
            diag_reset_time: Duration::from_millis(300),
            hcb_mode: false,
            mur_time: Duration::from_millis(5),
            doorbell_latency: Duration::from_micros(2),
            completion_latency: Duration::from_micros(20),
            port_enable_time: Duration::from_millis(2),
            num_phys: 8,
            devices: vec![DeviceConfig::ssp(9, 0), DeviceConfig::ssp(10, 1)],
            ioc_page8_flags: cfgw::IOCPAGE8_FLAGS_RESERVED_TARGETID_0,
            events_need_ack: true,
        }
    }
}

/// A fault the test makes happen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inject {
    /// The IOC faults with `code`.
    Fault {
        /// The fault code.
        code: u16,
    },
    /// The IOC goes into COREDUMP with `code` for `lasts`, then FAULT.
    Coredump {
        /// The code.
        code: u16,
        /// How long the coredump runs.
        lasts: Duration,
    },
    /// SCSI IO requests are taken but not answered until task management
    /// or a reset ends them.
    Hang,
    /// Stop holding SCSI IO.
    Unhang,
    /// The next config request fails with this status.
    ConfigStatus(IocStatus),
    /// Task management replies `TM_FAILED` and ends nothing.
    TaskMgmtFails,
    /// The handshake stops answering (no reply words).
    MuteHandshake,
    /// IOC Init fails once with `INVALID_FIELD`.
    IocInitFailsOnce,
    /// The doorbell shows `MPI2_DOORBELL_USED` while idle.
    DoorbellStuck,
}

/// What the IOC executed, for tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Executed {
    /// The function.
    pub function: u8,
    /// The SMID (zero for handshake messages).
    pub smid: u16,
    /// The descriptor's MSI-X index.
    pub msix: u8,
    /// The status it was answered with.
    pub status: IocStatus,
}

#[derive(Debug, Clone)]
enum Hs {
    Idle,
    Started { dwords: u8 },
    Receiving { want: u8, got: Vec<u32> },
    Replying { words: Vec<u16>, pos: usize },
}

#[derive(Debug, Clone)]
enum Post {
    Success { smid: u16 },
    Address { smid: u16, frame: Vec<u8> },
}

#[derive(Debug, Clone)]
struct Pending {
    at: Instant,
    msix: u8,
    post: Post,
}

#[derive(Debug, Clone, Copy)]
struct Init {
    request_base: u64,
    request_bytes: usize,
    reply_free: u64,
    reply_post: u64,
    free_depth: u16,
    post_depth: u16,
    queues: u8,
    sense_high: u32,
    reply_high: u32,
}

#[derive(Debug, Clone, Copy)]
struct Held {
    smid: u16,
    msix: u8,
    handle: u16,
    lun: u64,
}

struct Disk {
    cfg: DeviceConfig,
    scsi: ScsiModel,
    present: bool,
}

/// The model. See the [crate docs](crate).
pub struct Mpt3sasModel {
    cfg: ModelConfig,
    presence: Presence,
    now: Instant,
    state: IocState,
    fault_code: u16,
    ready_at: Option<Instant>,
    coredump_until: Option<Instant>,
    hs: Hs,
    used: bool,
    ioc2sys: bool,
    sys2ioc_until: Option<Instant>,
    mask: u32,
    seq: usize,
    diag: HostDiagnostic,
    reset_until: Option<Instant>,
    hcb_size: u32,
    desc_low: u32,
    init: Option<Init>,
    free_ioc: u16,
    free_host: u16,
    post_ioc: [u16; 32],
    post_host: [u16; 32],
    masks: [u32; ev::EVENTMASK_WORDS],
    events_on: bool,
    port_enabled: bool,
    context: u32,
    pending: VecDeque<Pending>,
    held: Vec<Held>,
    hang: bool,
    config_status: Option<IocStatus>,
    tm_fails: bool,
    mute: bool,
    init_fails: bool,
    stuck: bool,
    disks: Vec<Disk>,
    executed: Vec<Executed>,
    unacked: Vec<u32>,
    overflows: u32,
    starved: u32,
    diag_resets: u32,
    murs: u32,
}

impl Mpt3sasModel {
    /// An IOC as `cfg` describes, powered on.
    #[must_use]
    pub fn new(mut cfg: ModelConfig) -> Self {
        cfg.facts.msg_version = cfg.version.msg_version();
        let disks = cfg
            .devices
            .iter()
            .map(|d| Disk {
                cfg: d.clone(),
                scsi: ScsiModel::new(d.disk),
                present: true,
            })
            .collect();
        let start = cfg.start;
        let boot = cfg.boot;
        Self {
            presence: Presence::new(regs::REG_WINDOW),
            now: Instant::ZERO,
            state: start,
            fault_code: 0,
            ready_at: (start == IocState::Reset).then_some(Instant::ZERO + boot),
            coredump_until: None,
            hs: Hs::Idle,
            used: false,
            ioc2sys: false,
            sys2ioc_until: None,
            mask: 0xffff_ffff,
            seq: 0,
            diag: HostDiagnostic(0),
            reset_until: None,
            hcb_size: 0,
            desc_low: 0,
            init: None,
            free_ioc: 0,
            free_host: 0,
            post_ioc: [0; 32],
            post_host: [0; 32],
            masks: [u32::MAX; ev::EVENTMASK_WORDS],
            events_on: false,
            port_enabled: false,
            context: 0,
            pending: VecDeque::new(),
            held: Vec::new(),
            hang: false,
            config_status: None,
            tm_fails: false,
            mute: false,
            init_fails: false,
            stuck: false,
            disks,
            executed: Vec::new(),
            unacked: Vec::new(),
            overflows: 0,
            starved: 0,
            diag_resets: 0,
            murs: 0,
            cfg,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The IOC state.
    #[must_use]
    pub fn state(&self) -> IocState {
        self.state
    }
    /// Everything the IOC executed so far.
    #[must_use]
    pub fn executed(&self) -> &[Executed] {
        &self.executed
    }
    /// The SCSI target with device handle `handle`.
    #[must_use]
    pub fn disk(&self, handle: u16) -> Option<&ScsiModel> {
        self.disks
            .iter()
            .find(|d| d.cfg.handle == handle)
            .map(|d| &d.scsi)
    }
    /// The SCSI target with device handle `handle`, mutably.
    pub fn disk_mut(&mut self, handle: u16) -> Option<&mut ScsiModel> {
        self.disks
            .iter_mut()
            .find(|d| d.cfg.handle == handle)
            .map(|d| &mut d.scsi)
    }
    /// Replies and SCSI IO waiting for their latency, and requests held.
    #[must_use]
    pub fn in_flight(&self) -> (usize, usize) {
        (self.pending.len(), self.held.len())
    }
    /// Event contexts sent with `AckRequired` and not acknowledged.
    #[must_use]
    pub fn unacked(&self) -> &[u32] {
        &self.unacked
    }
    /// The event masks Event Notification set.
    #[must_use]
    pub fn event_masks(&self) -> [u32; ev::EVENTMASK_WORDS] {
        self.masks
    }
    /// Reply descriptors that found their slot still in use, and replies
    /// that waited for a free reply frame.
    #[must_use]
    pub fn overflows(&self) -> (u32, u32) {
        (self.overflows, self.starved)
    }
    /// Diagnostic resets and message unit resets done.
    #[must_use]
    pub fn resets(&self) -> (u32, u32) {
        (self.diag_resets, self.murs)
    }
    /// `HostInterruptMask` as written.
    #[must_use]
    pub fn interrupt_mask(&self) -> HostInterruptMask {
        HostInterruptMask(self.mask)
    }
    /// `HostMSIxVectors` IOC Init carried, if it came.
    #[must_use]
    pub fn msix_vectors(&self) -> Option<u8> {
        self.init.map(|i| i.queues)
    }

    /// Make a fault happen.
    pub fn inject(&mut self, cx: &mut Ctx, f: Inject) {
        self.advance(cx);
        match f {
            Inject::Fault { code } => self.fault(code),
            Inject::Coredump { code, lasts } => {
                self.state = IocState::Coredump;
                self.fault_code = code;
                self.coredump_until = Some(self.now + lasts);
            }
            Inject::Hang => self.hang = true,
            Inject::Unhang => self.hang = false,
            Inject::ConfigStatus(s) => self.config_status = Some(s),
            Inject::TaskMgmtFails => self.tm_fails = true,
            Inject::MuteHandshake => self.mute = true,
            Inject::IocInitFailsOnce => self.init_fails = true,
            Inject::DoorbellStuck => self.stuck = true,
        }
    }

    /// Leave the bus: every register reads all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Hot-plug an end device: a topology change list (target added) if
    /// the ports are enabled.
    pub fn add_device(&mut self, cx: &mut Ctx, d: DeviceConfig) {
        self.advance(cx);
        let (handle, phy) = (d.handle, d.phy);
        self.disks.retain(|x| x.cfg.handle != handle);
        self.disks.push(Disk {
            scsi: ScsiModel::new(d.disk),
            cfg: d,
            present: true,
        });
        if self.port_enabled {
            self.topology_event(&[(phy, handle, 1, 0xa0)]);
        }
    }

    /// Hot-unplug an end device: requests to it held by the IOC end with
    /// `SCSI_DEVICE_NOT_THERE`, and a topology change list (target not
    /// responding) follows.
    pub fn remove_device(&mut self, cx: &mut Ctx, handle: u16) {
        self.advance(cx);
        let Some(d) = self.disks.iter_mut().find(|d| d.cfg.handle == handle) else {
            return;
        };
        d.present = false;
        let phy = d.cfg.phy;
        let gone: Vec<Held> = self
            .held
            .iter()
            .filter(|h| h.handle == handle)
            .copied()
            .collect();
        self.held.retain(|h| h.handle != handle);
        for h in gone {
            let r = ScsiIoReply {
                dev_handle: handle,
                ioc_status: IocStatus::SCSI_DEVICE_NOT_THERE,
                ..ScsiIoReply::default()
            };
            self.queue(
                h.msix,
                Post::Address {
                    smid: h.smid,
                    frame: r.to_bytes().to_vec(),
                },
            );
        }
        if self.port_enabled {
            self.topology_event(&[(phy, handle, 2, 0x0a)]);
        }
    }

    // ------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------

    fn fault(&mut self, code: u16) {
        self.state = IocState::Fault;
        self.fault_code = code;
        self.coredump_until = None;
    }

    /// Everything the IOC knew of the host goes (a reset).
    fn forget(&mut self) {
        self.hs = Hs::Idle;
        self.used = false;
        self.ioc2sys = false;
        self.sys2ioc_until = None;
        self.init = None;
        self.pending.clear();
        self.held.clear();
        self.events_on = false;
        self.port_enabled = false;
        self.masks = [u32::MAX; ev::EVENTMASK_WORDS];
        self.unacked.clear();
        self.mask = 0xffff_ffff;
        self.hang = false;
        self.stuck = false;
        self.mute = false;
    }

    fn doorbell(&self) -> u32 {
        let data = match (&self.hs, self.state) {
            (Hs::Replying { words, pos }, _) => u32::from(words.get(*pos).copied().unwrap_or(0)),
            (_, IocState::Fault | IocState::Coredump) => u32::from(self.fault_code),
            _ => 0,
        };
        let used = if self.used || self.stuck {
            MPI2_DOORBELL_USED
        } else {
            0
        };
        self.state.doorbell() | used | data
    }

    fn his(&self) -> u32 {
        let mut v = HostInterruptStatus(0);
        if self.ioc2sys {
            v = v.with(HostInterruptStatus::IOC2SYS_DB_STATUS, 1);
        }
        if self.sys2ioc_until.is_some() {
            v = v.with(HostInterruptStatus::SYS2IOC_DB_STATUS, 1);
        }
        if self.reply_pending() {
            v = v.with(HostInterruptStatus::REPLY_DESCRIPTOR_INTERRUPT, 1);
        }
        v.0
    }

    fn reply_pending(&self) -> bool {
        self.init.is_some_and(|i| {
            (0..usize::from(i.queues.max(1))).any(|q| self.post_ioc[q] != self.post_host[q])
        })
    }

    fn advance(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        if now > self.now {
            self.now = now;
        }
        if self.sys2ioc_until.is_some_and(|t| t <= now) {
            self.sys2ioc_until = None;
        }
        if self.coredump_until.is_some_and(|t| t <= now) {
            self.coredump_until = None;
            self.state = IocState::Fault;
        }
        if self.reset_until.is_some_and(|t| t <= now) {
            self.reset_until = None;
            self.diag = self.diag.without(HostDiagnostic::RESET_ADAPTER);
            if self.cfg.hcb_mode {
                self.diag = self.diag.with(HostDiagnostic::HCB_MODE, 1);
            }
        }
        if self.ready_at.is_some_and(|t| t <= now) {
            self.ready_at = None;
            if self.state == IocState::Reset {
                self.state = IocState::Ready;
            }
        }
        while self
            .pending
            .front()
            .is_some_and(|p| p.at <= now && matches!(self.state, IocState::Operational))
        {
            let p = self.pending.pop_front().unwrap();
            if !self.deliver(cx, &p) {
                self.pending.push_front(p);
                break;
            }
        }
    }

    fn next_wake(&self) -> Option<Instant> {
        [
            self.sys2ioc_until,
            self.coredump_until,
            self.reset_until,
            self.ready_at,
            self.pending.front().map(|p| p.at),
        ]
        .into_iter()
        .flatten()
        .min()
    }

    // ------------------------------------------------------------------
    // The doorbell handshake
    // ------------------------------------------------------------------

    fn host_doorbell_write(&mut self, cx: &mut Ctx, v: u32) {
        let lat = self.cfg.doorbell_latency;
        self.sys2ioc_until = Some(self.now + lat);
        match std::mem::replace(&mut self.hs, Hs::Idle) {
            Hs::Idle => {
                let f = (v >> 24) as u8;
                if matches!(
                    self.state,
                    IocState::Fault | IocState::Coredump | IocState::Reset
                ) {
                    return;
                }
                match f {
                    function::HANDSHAKE => {
                        self.used = true;
                        self.ioc2sys = true;
                        self.hs = Hs::Started {
                            dwords: (v >> 16) as u8,
                        };
                    }
                    function::IOC_MESSAGE_UNIT_RESET => {
                        self.murs += 1;
                        self.forget();
                        self.state = IocState::Reset;
                        self.ready_at = Some(self.now + self.cfg.mur_time);
                    }
                    _ => {}
                }
            }
            Hs::Started { dwords } | Hs::Receiving { want: dwords, .. } if dwords == 0 => {
                self.hs = Hs::Idle;
            }
            Hs::Started { dwords } => {
                self.receive(cx, dwords, vec![v]);
            }
            Hs::Receiving { want, mut got } => {
                got.push(v);
                self.receive(cx, want, got);
            }
            r @ Hs::Replying { .. } => self.hs = r,
        }
    }

    fn receive(&mut self, cx: &mut Ctx, want: u8, got: Vec<u32>) {
        if got.len() < usize::from(want) {
            self.hs = Hs::Receiving { want, got };
            return;
        }
        let bytes: Vec<u8> = got.iter().flat_map(|w| w.to_le_bytes()).collect();
        let reply = self.handshake_message(cx, &bytes);
        if self.mute {
            self.hs = Hs::Idle;
            return;
        }
        let len = usize::from(reply.get(2).copied().unwrap_or(0)) * 4;
        let mut r = reply;
        r.resize(len.max(4), 0);
        let words = r
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| u16::from_le_bytes(*c))
            .collect();
        self.hs = Hs::Replying { words, pos: 0 };
        self.ioc2sys = true;
    }

    fn host_his_write(&mut self) {
        self.ioc2sys = false;
        if let Hs::Replying { words, pos } = &mut self.hs {
            *pos += 1;
            self.ioc2sys = true;
            if *pos >= words.len() {
                // The last interrupt: the handshake is over.
                self.hs = Hs::Idle;
                self.used = false;
            }
        }
    }

    fn handshake_message(&mut self, _cx: &mut Ctx, b: &[u8]) -> Vec<u8> {
        let f = b.get(3).copied().unwrap_or(0xff);
        let ready = matches!(self.state, IocState::Ready | IocState::Operational);
        let reply = match f {
            function::IOC_FACTS => {
                let mut facts = self.cfg.facts;
                facts.ioc_status = IocStatus::SUCCESS;
                facts.to_bytes().to_vec()
            }
            function::PORT_FACTS => PortFacts {
                port_number: b[6],
                port_type: ioc::PORTTYPE_SAS_PHYSICAL,
                max_posted_cmd_buffers: 0,
                ..PortFacts::default()
            }
            .to_bytes()
            .to_vec(),
            function::IOC_INIT => {
                let st = if !ready || self.state == IocState::Operational {
                    IocStatus::INVALID_STATE
                } else if self.init_fails {
                    self.init_fails = false;
                    IocStatus::INVALID_FIELD
                } else {
                    self.ioc_init(&IocInit::parse(b))
                };
                default_reply(function::IOC_INIT, st, 0).to_vec()
            }
            f => default_reply(f, IocStatus::INVALID_FUNCTION, 0).to_vec(),
        };
        let status = mpt3sas::wire::ReplyHeader::parse(&reply[..]).ioc_status;
        self.executed.push(Executed {
            function: f,
            smid: 0,
            msix: 0,
            status,
        });
        reply
    }

    fn ioc_init(&mut self, i: &IocInit) -> IocStatus {
        if i.msg_version >> 8 != 2
            || i.reply_free_queue_depth == 0
            || i.reply_descriptor_post_queue_depth < RDPQ_DEPTH_MIN
            || !i.reply_descriptor_post_queue_depth.is_multiple_of(16)
            || i.system_request_frame_size == 0
            || i.host_msix_vectors > self.cfg.facts.max_msix_vectors
        {
            return IocStatus::INVALID_FIELD;
        }
        self.init = Some(Init {
            request_base: i.system_request_frame_base_address,
            request_bytes: usize::from(i.system_request_frame_size) * 4,
            reply_free: i.reply_free_queue_address,
            reply_post: i.reply_descriptor_post_queue_address,
            free_depth: i.reply_free_queue_depth,
            post_depth: i.reply_descriptor_post_queue_depth,
            queues: i.host_msix_vectors,
            sense_high: i.sense_buffer_address_high,
            reply_high: i.system_reply_address_high,
        });
        self.free_ioc = 0;
        self.free_host = 0;
        self.post_ioc = [0; 32];
        self.post_host = [0; 32];
        self.state = IocState::Operational;
        IocStatus::SUCCESS
    }

    // ------------------------------------------------------------------
    // Diagnostics
    // ------------------------------------------------------------------

    fn write_sequence(&mut self, v: u32) {
        let v = v & 0xf;
        if v == WRITE_SEQUENCE_KEYS[0] {
            // The flush key restarts the sequence and locks the register.
            self.seq = 1;
            self.diag = self.diag.without(HostDiagnostic::DIAG_WRITE_ENABLE);
            return;
        }
        if self.seq > 0
            && self.seq < WRITE_SEQUENCE_KEYS.len()
            && v == WRITE_SEQUENCE_KEYS[self.seq]
        {
            self.seq += 1;
            if self.seq == WRITE_SEQUENCE_KEYS.len() {
                self.diag = self.diag.with(HostDiagnostic::DIAG_WRITE_ENABLE, 1);
                self.seq = 0;
            }
        } else {
            self.seq = 0;
        }
    }

    fn host_diag_write(&mut self, v: u32) {
        if !self.diag.is_set(HostDiagnostic::DIAG_WRITE_ENABLE) {
            return;
        }
        let w = HostDiagnostic(v);
        if w.is_set(HostDiagnostic::RESET_ADAPTER) && self.reset_until.is_none() {
            self.diag_resets += 1;
            self.forget();
            self.state = IocState::Reset;
            self.ready_at = None;
            self.diag = self
                .diag
                .with(HostDiagnostic::RESET_ADAPTER, 1)
                .with(HostDiagnostic::HOLD_IOC_RESET, 1)
                .with(HostDiagnostic::RESET_HISTORY, 1);
            self.reset_until = Some(self.now + self.cfg.diag_reset_time);
            return;
        }
        if self.reset_until.is_none()
            && self.diag.is_set(HostDiagnostic::HOLD_IOC_RESET)
            && !w.is_set(HostDiagnostic::HOLD_IOC_RESET)
        {
            self.diag = self.diag.without(HostDiagnostic::HOLD_IOC_RESET);
            self.ready_at = Some(self.now + self.cfg.boot);
        }
        if w.get(HostDiagnostic::BOOT_DEVICE_SELECT) == regs::BOOT_DEVICE_SELECT_HCDW {
            self.diag = self.diag.with(
                HostDiagnostic::BOOT_DEVICE_SELECT,
                regs::BOOT_DEVICE_SELECT_HCDW,
            );
        }
    }

    // ------------------------------------------------------------------
    // The message unit
    // ------------------------------------------------------------------

    fn queue(&mut self, msix: u8, post: Post) {
        let at = self.now + self.cfg.completion_latency;
        self.pending.push_back(Pending { at, msix, post });
    }

    /// Put `p` on its reply queue; false if it must wait (no reply frame).
    fn deliver(&mut self, bus: &mut Bus, p: &Pending) -> bool {
        let Some(init) = self.init else {
            return true;
        };
        let q = usize::from(p.msix).min(usize::from(init.queues.max(1)) - 1);
        let desc = match &p.post {
            Post::Success { smid } => ReplyDescriptor::Success {
                msix: q as u8,
                smid: *smid,
            },
            Post::Address { smid, frame } => {
                if self.free_ioc == self.free_host {
                    self.starved += 1;
                    return false;
                }
                let at = init.reply_free + 4 * u64::from(self.free_ioc);
                let low = bus.read_u32_le(BusAddr(at));
                self.free_ioc = next(self.free_ioc, init.free_depth);
                let addr = u64::from(init.reply_high) << 32 | u64::from(low);
                bus.write(BusAddr(addr), frame);
                ReplyDescriptor::Address {
                    msix: q as u8,
                    smid: *smid,
                    frame: low,
                }
            }
        };
        let slot = init.reply_post
            + 8 * (q as u64 * u64::from(init.post_depth) + u64::from(self.post_ioc[q]));
        if bus.read_u64_le(BusAddr(slot)) != UNUSED
            || next(self.post_ioc[q], init.post_depth) == self.post_host[q]
        {
            self.overflows += 1;
        }
        bus.write_u64_le(BusAddr(slot), desc.encode());
        self.post_ioc[q] = next(self.post_ioc[q], init.post_depth);
        true
    }

    fn post_request(&mut self, cx: &mut Ctx, w: u64) {
        let Some(d) = RequestDescriptor::decode(w) else {
            return;
        };
        let Some(init) = self.init else {
            return;
        };
        if self.state != IocState::Operational {
            return;
        }
        let smid = d.smid();
        let mut frame = vec![0u8; init.request_bytes];
        cx.read(
            BusAddr(init.request_base + u64::from(smid) * init.request_bytes as u64),
            &mut frame,
        );
        let f = frame[3];
        let msix = d.msix();
        let status = match (d, f) {
            (
                RequestDescriptor::ScsiIo { .. } | RequestDescriptor::FastPath { .. },
                function::SCSI_IO_REQUEST,
            ) => self.scsi_io(cx, smid, msix, &frame),
            (RequestDescriptor::HighPriority { .. }, function::SCSI_TASK_MGMT) => {
                self.task_mgmt(smid, msix, &frame)
            }
            (RequestDescriptor::Default { .. }, function::CONFIG) => {
                self.config_request(cx, smid, msix, &frame)
            }
            (RequestDescriptor::Default { .. }, function::EVENT_NOTIFICATION) => {
                self.masks = ev::event_masks_of(&frame[..]);
                self.events_on = true;
                self.reply_default(smid, msix, f, IocStatus::SUCCESS)
            }
            (RequestDescriptor::Default { .. }, function::EVENT_ACK) => {
                let ctx = u32::from_le_bytes([frame[0x10], frame[0x11], frame[0x12], frame[0x13]]);
                self.unacked.retain(|&c| c != ctx);
                self.reply_default(smid, msix, f, IocStatus::SUCCESS)
            }
            (RequestDescriptor::Default { .. }, function::PORT_ENABLE) => {
                self.port_enable(smid, msix)
            }
            _ => self.reply_default(smid, msix, f, IocStatus::INVALID_FUNCTION),
        };
        self.executed.push(Executed {
            function: f,
            smid,
            msix,
            status,
        });
    }

    fn reply_default(&mut self, smid: u16, msix: u8, f: u8, st: IocStatus) -> IocStatus {
        self.queue(
            msix,
            Post::Address {
                smid,
                frame: default_reply(f, st, 0).to_vec(),
            },
        );
        st
    }

    fn sgl_format(&self) -> SgeFormat {
        if self.cfg.version.ieee_sgl() {
            SgeFormat::Ieee
        } else {
            SgeFormat::Mpi
        }
    }

    fn scsi_io(&mut self, cx: &mut Ctx, smid: u16, msix: u8, frame: &[u8]) -> IocStatus {
        let io = ScsiIo::parse(frame);
        let Some(di) = self
            .disks
            .iter()
            .position(|d| d.cfg.handle == io.dev_handle && d.present)
        else {
            let r = ScsiIoReply {
                dev_handle: io.dev_handle,
                ioc_status: IocStatus::SCSI_DEVICE_NOT_THERE,
                ..ScsiIoReply::default()
            };
            self.queue(
                msix,
                Post::Address {
                    smid,
                    frame: r.to_bytes().to_vec(),
                },
            );
            return IocStatus::SCSI_DEVICE_NOT_THERE;
        };
        if self.hang {
            self.held.push(Held {
                smid,
                msix,
                handle: io.dev_handle,
                lun: io.lun,
            });
            return IocStatus::SUCCESS;
        }
        let mut segs = Vec::new();
        let walked = sgl::walk(
            self.sgl_format(),
            frame,
            |addr, buf| cx.read(BusAddr(addr), buf),
            |s| segs.push(s),
        );
        if walked.is_err() {
            let r = ScsiIoReply {
                dev_handle: io.dev_handle,
                ioc_status: IocStatus::INVALID_SGL,
                ..ScsiIoReply::default()
            };
            self.queue(
                msix,
                Post::Address {
                    smid,
                    frame: r.to_bytes().to_vec(),
                },
            );
            return IocStatus::INVALID_SGL;
        }
        let cdb = io.cdb.bytes[..usize::from(io.cdb.len)].to_vec();
        let disk = &mut self.disks[di].scsi;
        let out = if io.direction == Direction::Out {
            let want = disk.data_out_len(&cdb).min(io.data_len as usize);
            let mut d = vec![0u8; want];
            gather(cx, &segs, &mut d);
            d
        } else {
            Vec::new()
        };
        let Some(rsp) = disk.execute(io.lun, &cdb, &out) else {
            let r = ScsiIoReply {
                dev_handle: io.dev_handle,
                ioc_status: IocStatus::SCSI_DEVICE_NOT_THERE,
                ..ScsiIoReply::default()
            };
            self.queue(
                msix,
                Post::Address {
                    smid,
                    frame: r.to_bytes().to_vec(),
                },
            );
            return IocStatus::SCSI_DEVICE_NOT_THERE;
        };
        let mut moved = if io.direction == Direction::Out {
            out.len() as u32
        } else {
            0
        };
        if io.direction == Direction::In {
            let n = rsp.data.len().min(io.data_len as usize);
            scatter(cx, &segs, &rsp.data[..n]);
            moved = n as u32;
        }
        let mut r = ScsiIoReply {
            dev_handle: io.dev_handle,
            scsi_status: rsp.status.raw(),
            transfer_count: moved,
            ..ScsiIoReply::default()
        };
        if rsp.status == Status::Good && moved == io.data_len {
            self.queue(msix, Post::Success { smid });
            return IocStatus::SUCCESS;
        }
        if rsp.status == Status::Good {
            r.ioc_status = IocStatus::SCSI_DATA_UNDERRUN;
        }
        if !rsp.sense.is_empty() {
            let n = rsp.sense.len().min(mpt3sas::wire::scsi_io::SENSE_BYTES);
            let addr =
                u64::from(self.init.map_or(0, |i| i.sense_high)) << 32 | u64::from(io.sense_low);
            cx.write(BusAddr(addr), &rsp.sense[..n]);
            r.scsi_state |= state::AUTOSENSE_VALID;
            r.sense_count = n as u32;
        }
        let st = r.ioc_status;
        self.queue(
            msix,
            Post::Address {
                smid,
                frame: r.to_bytes().to_vec(),
            },
        );
        st
    }

    fn terminate(&mut self, h: Held) {
        let r = ScsiIoReply {
            dev_handle: h.handle,
            ioc_status: IocStatus::SCSI_TASK_TERMINATED,
            scsi_state: state::TERMINATED,
            ..ScsiIoReply::default()
        };
        // Ahead of the task management reply, as an IOC completes them.
        let at = self.now;
        self.pending.push_back(Pending {
            at,
            msix: h.msix,
            post: Post::Address {
                smid: h.smid,
                frame: r.to_bytes().to_vec(),
            },
        });
    }

    fn task_mgmt(&mut self, smid: u16, msix: u8, frame: &[u8]) -> IocStatus {
        let Some(tm) = TaskMgmt::parse(frame) else {
            return self.reply_default(
                smid,
                msix,
                function::SCSI_TASK_MGMT,
                IocStatus::INVALID_FIELD,
            );
        };
        let mut reply = TaskMgmtReply {
            dev_handle: tm.dev_handle,
            response_code: RSP_TM_COMPLETE,
            task_type: tm.task_type.raw(),
            ..TaskMgmtReply::default()
        };
        if self.tm_fails {
            reply.response_code = 0x05; // MPI2_SCSITASKMGMT_RSP_TM_FAILED
        } else {
            let hit: Vec<Held> = self
                .held
                .iter()
                .filter(|h| {
                    h.handle == tm.dev_handle
                        && match tm.task_type {
                            TaskType::AbortTask | TaskType::QueryTask => h.smid == tm.task_mid,
                            TaskType::LogicalUnitReset | TaskType::AbortTaskSet => h.lun == tm.lun,
                            TaskType::TargetReset => true,
                        }
                })
                .copied()
                .collect();
            if tm.task_type != TaskType::QueryTask {
                self.held.retain(|h| !hit.iter().any(|x| x.smid == h.smid));
                for h in &hit {
                    self.terminate(*h);
                }
            }
            reply.termination_count = hit.len() as u32;
        }
        self.queue(
            msix,
            Post::Address {
                smid,
                frame: reply.to_bytes().to_vec(),
            },
        );
        reply.ioc_status
    }

    fn config_request(&mut self, cx: &mut Ctx, smid: u16, msix: u8, frame: &[u8]) -> IocStatus {
        let req = ConfigRequest::parse(frame);
        let page = match (
            req.header.page_type & cfgw::PAGETYPE_MASK,
            req.header.number,
            req.header.ext_type,
        ) {
            (cfgw::PAGETYPE_IOC, 8, _) => Some(Page::Ioc8),
            (cfgw::PAGETYPE_EXTENDED, 0, cfgw::EXTPAGETYPE_SAS_IO_UNIT) => Some(Page::SasIoUnit0),
            (cfgw::PAGETYPE_EXTENDED, 0, cfgw::EXTPAGETYPE_SAS_DEVICE) => Some(Page::SasDevice0),
            _ => None,
        };
        let bytes = page.and_then(|p| self.page_bytes(p, req.page_address));
        let mut st = if bytes.is_some() {
            IocStatus::SUCCESS
        } else {
            IocStatus::CONFIG_INVALID_PAGE
        };
        if let Some(s) = self.config_status.take() {
            st = s;
        }
        let mut header = req.header;
        if let (Some(p), Some(b)) = (page, &bytes) {
            let (ty, number, version, ext) = p.id();
            header = PageHeader {
                version,
                number,
                page_type: ty,
                ext_type: ext,
                length: if p.is_extended() {
                    0
                } else {
                    (b.len() / 4) as u8
                },
                ext_length: if p.is_extended() {
                    (b.len() / 4) as u16
                } else {
                    0
                },
            };
            if st.is_success()
                && req.action == action::PAGE_READ_CURRENT
                && let Some(seg) = req.buffer
            {
                let n = b.len().min(seg.len as usize);
                cx.write(seg.addr, &b[..n]);
            }
        }
        let r = ConfigReply {
            action: req.action,
            ioc_status: st,
            log_info: 0,
            header,
        };
        self.queue(
            msix,
            Post::Address {
                smid,
                frame: r.to_bytes().to_vec(),
            },
        );
        st
    }

    fn page_bytes(&self, page: Page, address: u32) -> Option<Vec<u8>> {
        match page {
            Page::Ioc8 => Some(
                IocPage8 {
                    num_devs_per_enclosure: 0,
                    max_persistent_entries: 128,
                    max_num_physical_mapped_ids: 0,
                    flags: self.cfg.ioc_page8_flags,
                    ir_volume_mapping_flags: 0,
                }
                .to_bytes()
                .to_vec(),
            ),
            Page::SasIoUnit0 => {
                let n = self.cfg.num_phys;
                let mut b = vec![0u8; cfgw::sas_iounit0_bytes(n)];
                let len = b.len();
                cfgw::put_page_header(&mut b, Page::SasIoUnit0, len);
                b[cfgw::SAS_IOUNIT0_NUM_PHYS] = n;
                for i in 0..n {
                    let d = self.disks.iter().find(|d| d.present && d.cfg.phy == i);
                    SasIoUnit0Phy {
                        port: i,
                        port_flags: 0,
                        phy_flags: 0,
                        negotiated_link_rate: if d.is_some() { 0x0a } else { 0 },
                        controller_phy_device_info: device_info::SSP_INITIATOR,
                        attached_dev_handle: d.map_or(0, |d| d.cfg.handle),
                        controller_dev_handle: u16::from(i) + 1,
                        discovery_status: 0,
                    }
                    .encode(&mut b, i);
                }
                Some(b)
            }
            Page::SasDevice0 => {
                if address & 0xf000_0000 != cfgw::SAS_DEVICE_PGAD_FORM_HANDLE {
                    return None;
                }
                let handle = address as u16;
                let d = self
                    .disks
                    .iter()
                    .find(|d| d.cfg.handle == handle && d.present)?;
                let target = if d.cfg.sata {
                    device_info::SATA_DEVICE | device_info::STP_TARGET
                } else {
                    device_info::SSP_TARGET
                };
                Some(
                    SasDevicePage0 {
                        slot: u16::from(d.cfg.phy),
                        enclosure_handle: 1,
                        sas_address: d.cfg.sas_address,
                        parent_dev_handle: u16::from(d.cfg.phy) + 1,
                        phy_num: d.cfg.phy,
                        access_status: 0,
                        dev_handle: handle,
                        device_info: device_info::END_DEVICE | device_info::DIRECT_ATTACH | target,
                        flags: cfgw::SAS_DEVICE0_FLAGS_DEVICE_PRESENT,
                        physical_port: d.cfg.phy,
                        device_name: d.cfg.sas_address,
                    }
                    .to_bytes()
                    .to_vec(),
                )
            }
        }
    }

    fn port_enable(&mut self, smid: u16, msix: u8) -> IocStatus {
        let at = self.now + self.cfg.port_enable_time;
        self.port_enabled = true;
        self.discovery_event(DISC_RC_STARTED, at);
        let phys: Vec<(u8, u16, u8, u8)> = self
            .disks
            .iter()
            .filter(|d| d.present)
            .map(|d| (d.cfg.phy, d.cfg.handle, 1, 0xa0))
            .collect();
        if !phys.is_empty() {
            self.topology_event_at(&phys, at);
        }
        self.discovery_event(DISC_RC_COMPLETED, at);
        self.pending.push_back(Pending {
            at,
            msix,
            post: Post::Address {
                smid,
                frame: default_reply(function::PORT_ENABLE, IocStatus::SUCCESS, 0).to_vec(),
            },
        });
        IocStatus::SUCCESS
    }

    fn event_frame(&mut self, event: u16, ack: bool, data: &[u8]) -> Option<Vec<u8>> {
        if !self.events_on || !ev::unmasked(&self.masks, event) {
            return None;
        }
        self.context += 1;
        let mut f = vec![0u8; EVENT_DATA + data.len()];
        EventReply {
            data_dwords: (data.len() / 4) as u16,
            ack_required: ack,
            ioc_status: IocStatus::SUCCESS,
            event,
            context: self.context,
        }
        .encode(&mut f);
        f[EVENT_DATA..].copy_from_slice(data);
        if ack {
            self.unacked.push(self.context);
        }
        Some(f)
    }

    fn discovery_event(&mut self, reason: u8, at: Instant) {
        let d = Discovery {
            flags: 0,
            reason_code: reason,
            physical_port: 0,
            discovery_status: 0,
        }
        .to_bytes();
        if let Some(frame) = self.event_frame(code::SAS_DISCOVERY, false, &d) {
            self.pending.push_back(Pending {
                at,
                msix: 0,
                post: Post::Address { smid: 0, frame },
            });
        }
    }

    fn topology_event(&mut self, phys: &[(u8, u16, u8, u8)]) {
        let at = self.now + self.cfg.completion_latency;
        self.topology_event_at(phys, at);
    }

    /// A topology change list of `(phy, handle, reason, link rate)` entries.
    fn topology_event_at(&mut self, phys: &[(u8, u16, u8, u8)], at: Instant) {
        let mut t = TopologyChangeList {
            enclosure_handle: 1,
            expander_dev_handle: 0,
            num_phys: self.cfg.num_phys,
            num_entries: 0,
            start_phy_num: 0,
            exp_status: ExpStatus::NoExpander,
            physical_port: 0,
            phy: [TopoPhy::default(); MAX_TOPO_ENTRIES],
        };
        let n = phys.iter().map(|p| p.0).max().map_or(0, |m| m + 1);
        t.num_entries = n.min(MAX_TOPO_ENTRIES as u8);
        for &(phy, handle, reason, rate) in phys {
            if usize::from(phy) < MAX_TOPO_ENTRIES {
                t.phy[usize::from(phy)] = TopoPhy {
                    attached_dev_handle: handle,
                    link_rate: rate,
                    phy_status: reason,
                };
            }
        }
        for p in t.phy.iter_mut().take(usize::from(n)) {
            if p.attached_dev_handle == 0 {
                p.phy_status = 0x80 | 4; // vacant, no change
            }
        }
        let mut data = vec![0u8; 0x0c + 4 * usize::from(n)];
        t.encode(&mut data);
        let ack = self.cfg.events_need_ack;
        if let Some(frame) = self.event_frame(code::SAS_TOPOLOGY_CHANGE_LIST, ack, &data) {
            self.pending.push_back(Pending {
                at,
                msix: 0,
                post: Post::Address { smid: 0, frame },
            });
        }
    }

    // ------------------------------------------------------------------
    // Registers
    // ------------------------------------------------------------------

    fn read_reg(&mut self, off: usize) -> u32 {
        match off {
            o if o == regs::DOORBELL.offset => self.doorbell(),
            o if o == regs::HOST_INTERRUPT_STATUS.offset => self.his(),
            o if o == regs::HOST_INTERRUPT_MASK.offset => self.mask,
            o if o == regs::HOST_DIAGNOSTIC.offset => self.diag.raw(),
            o if o == regs::HCB_SIZE.offset => self.hcb_size,
            o if o == regs::REPLY_FREE_HOST_INDEX.offset => u32::from(self.free_host),
            _ => 0,
        }
    }

    fn write_reg(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        match off {
            o if o == regs::DOORBELL.offset => self.host_doorbell_write(cx, v),
            o if o == regs::HOST_INTERRUPT_STATUS.offset => self.host_his_write(),
            o if o == regs::HOST_INTERRUPT_MASK.offset => self.mask = v,
            o if o == regs::WRITE_SEQUENCE.offset => self.write_sequence(v),
            o if o == regs::HOST_DIAGNOSTIC.offset => self.host_diag_write(v),
            o if o == regs::HCB_SIZE.offset => self.hcb_size = v,
            o if o == regs::REPLY_FREE_HOST_INDEX.offset => {
                if let Some(i) = self.init {
                    self.free_host = (v as u16) % i.free_depth;
                }
            }
            o if o == regs::REPLY_POST_HOST_INDEX.offset => {
                let q = (v >> 24) as usize;
                if q < 32 {
                    self.post_host[q] = v as u16;
                }
            }
            o if (regs::SUP_REPLY_POST_HOST_INDEX.offset
                ..regs::SUP_REPLY_POST_HOST_INDEX.offset + 16 * 0x10)
                .contains(&o)
                && (o - regs::SUP_REPLY_POST_HOST_INDEX.offset).is_multiple_of(0x10) =>
            {
                let bank = (o - regs::SUP_REPLY_POST_HOST_INDEX.offset) / 0x10;
                let q = bank * 8 + ((v >> 24) & 7) as usize;
                if q < 32 {
                    self.post_host[q] = v as u16;
                }
            }
            o if o == regs::REQUEST_DESCRIPTOR_POST_LOW.offset => self.desc_low = v,
            o if o == regs::REQUEST_DESCRIPTOR_POST_HIGH.offset => {
                let w = u64::from(self.desc_low) | u64::from(v) << 32;
                self.post_request(cx, w);
            }
            _ => {}
        }
    }
}

fn next(i: u16, depth: u16) -> u16 {
    if u32::from(i) + 1 >= u32::from(depth) {
        0
    } else {
        i + 1
    }
}

fn gather(bus: &Bus, segs: &[Segment], out: &mut [u8]) {
    let mut at = 0;
    for s in segs {
        if at == out.len() {
            break;
        }
        let n = (s.len as usize).min(out.len() - at);
        bus.read(s.addr, &mut out[at..at + n]);
        at += n;
    }
}

fn scatter(bus: &mut Bus, segs: &[Segment], data: &[u8]) {
    let mut at = 0;
    for s in segs {
        if at == data.len() {
            break;
        }
        let n = (s.len as usize).min(data.len() - at);
        bus.write(s.addr, &data[at..at + n]);
        at += n;
    }
}

impl DwordRegs for Mpt3sasModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        self.advance(cx);
        self.read_reg(offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.advance(cx);
        self.write_reg(cx, offset, value);
        // A posted request with no latency answers at once.
        self.advance(cx);
    }
}

impl Device for Mpt3sasModel {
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
        let m = HostInterruptMask(self.mask);
        (self.reply_pending() && !m.is_set(HostInterruptMask::RIM))
            || (self.ioc2sys && !m.is_set(HostInterruptMask::DIM))
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        if !self.presence.is_present()
            || HostInterruptMask(self.mask).is_set(HostInterruptMask::RIM)
        {
            return Vec::new();
        }
        let Some(i) = self.init else {
            return Vec::new();
        };
        (0..usize::from(i.queues.max(1)))
            .filter(|&q| self.post_ioc[q] != self.post_host[q])
            .map(|q| q as u16)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boots_to_ready() {
        let mut m = Mpt3sasModel::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0));
        assert_eq!(m.read_dword(&mut cx, 0) >> 28, 0);
        m.tick(cx.at(Instant::ZERO + Duration::from_millis(10)));
        assert_eq!(m.read_dword(&mut cx, 0) >> 28, 1);
    }

    #[test]
    fn handshake_facts_word_by_word() {
        let mut m = Mpt3sasModel::new(ModelConfig {
            start: IocState::Ready,
            doorbell_latency: Duration::ZERO,
            ..ModelConfig::default()
        });
        let mut cx = Ctx::new(BusAddr(0));
        m.write_dword(&mut cx, 0, 0x4203_0000);
        assert_eq!(
            m.read_dword(&mut cx, 0x30) & 1,
            1,
            "IOC2SYS after the function"
        );
        m.write_dword(&mut cx, 0x30, 0);
        for w in [0x0300_0000u32, 0, 0] {
            m.write_dword(&mut cx, 0, w);
        }
        let mut bytes = Vec::new();
        loop {
            let his = m.read_dword(&mut cx, 0x30);
            assert_eq!(his & 1, 1);
            let db = m.read_dword(&mut cx, 0);
            if db & MPI2_DOORBELL_USED == 0 {
                break;
            }
            bytes.extend_from_slice(&(db as u16).to_le_bytes());
            m.write_dword(&mut cx, 0x30, 0);
        }
        let f = IocFacts::parse(&bytes[..]);
        assert_eq!(f.msg_version, 0x0205);
        assert_eq!(f.request_credit, 1000);
        assert_eq!(bytes.len(), ioc::IOC_FACTS_REPLY_BYTES);
    }

    #[test]
    fn diag_unlock_sequence() {
        let mut m = Mpt3sasModel::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0));
        for k in WRITE_SEQUENCE_KEYS {
            m.write_dword(&mut cx, 4, k);
        }
        assert!(HostDiagnostic(m.read_dword(&mut cx, 8)).is_set(HostDiagnostic::DIAG_WRITE_ENABLE));
        m.write_dword(&mut cx, 4, 0);
        assert!(
            !HostDiagnostic(m.read_dword(&mut cx, 8)).is_set(HostDiagnostic::DIAG_WRITE_ENABLE)
        );
    }
}
