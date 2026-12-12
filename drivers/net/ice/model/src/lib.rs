//! # pure-ice-model
//!
//! A software Intel E800 PF implementing [`sim::Device`], with a minimal
//! firmware behind its admin queue. Written from the register and command
//! definitions (`ice_hw_autogen.h`, `ice_adminq_cmd.h`, `libie/adminq.h`)
//! independently of the driver's sequences; it shares only the driver's
//! register names and the pure codecs in `ice::wire`:
//!
//! * resets: `PFGEN_CTRL.PFSWR` self-clearing after
//!   [`ModelConfig::reset_latency`] and returning the PF to power-on
//!   state; `GLGEN_RTRIG` core/global resets holding `GLGEN_RSTAT.DEVSTATE`
//!   busy and `GLNVM_ULD` incomplete for [`ModelConfig::global_reset_latency`]
//!   (and forgetting the package);
//! * the admin queue and the mailbox: rings at the programmed bases,
//!   commands executed when `ATQT` moves, completions written back with
//!   `DD|CMP` (and `ERR`), responses into the indirect buffers, `ATQH`
//!   advanced; events posted on the receive ring between `ARQH` and `ARQT`
//!   (overflow sets `ARQLEN.OVFL`);
//! * a firmware that answers Get Version, Queue Shutdown, Request/Release
//!   Resource (NVM, global configuration lock with its "done" state),
//!   List Device/Function Capabilities, Manage MAC Read, Clear PXE Mode,
//!   Clear PF Configuration, Get Switch Configuration, NVM Read (Shadow
//!   RAM), Query Scheduler Resources, Get Default Topology, Add/Delete
//!   Scheduler Elements (a TEID tree with layer and fan-out rules), Get
//!   Link Status (with link status events), Set Event Mask, Set MAC
//!   Configuration, Add/Free VSI, Add Switch Rules, Add/Disable Tx LAN
//!   Queues, Download Package (validating every buffer header, the lock
//!   and the "last" flag) and Get Package Info List;
//! * LAN queues: Tx rings fetched from the context Add Tx LAN Queues
//!   delivered (`DTYPE_DESC_DONE` written back on `RS`, VLAN insertion,
//!   TSO context recorded), Rx rings from `QRX_CONTEXT` once
//!   `QRX_CTRL.QENA_REQ` is acknowledged, frames steered by the switch
//!   rules into the VSI's first queue and written back in the flexible
//!   NIC format;
//! * interrupts: `PFINT_OICR` (read to clear), the control queue causes
//!   on the vector `PFINT_FW_CTL` names, queue causes through
//!   `QINT_TQCTL`/`QINT_RQCTL`, each vector gated by `GLINT_DYN_CTL`;
//! * fault injection ([`Fault`]) and [`IceModel::vanish`].

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(
    clippy::std_instead_of_core,
    clippy::alloc_instead_of_core,
    clippy::many_single_char_names
)]

pub mod pkg;

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::time::Duration;

use hw::{BusAddr, ByteSource, Instant, PciId};
use ice::quirks::{MacInfo, MacType, dev_id, mac_type};
use ice::regs::{self, ADMINQ, CqRegs, MAILBOXQ};
use ice::wire::aq::{self, AqFlags, AqRc, DESC_SIZE, Desc, Version, opc};
use ice::wire::caps::{self, Elem};
use ice::wire::ctx::RxqCtx;
use ice::wire::ddp::{self, Meta, PkgInfo, PkgVer};
use ice::wire::desc::{self, RxStatus0, RxWriteback, TxCmd, TxCtx, TxData};
use ice::wire::link::{self, LinkStatus, Speed};
use ice::wire::sched::{self, Node, elem_type};
use ice::wire::txq::AddedTxq;
use ice::wire::vsi::{self, Rule, SwCfgElem, VsiProps};
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// From a reset trigger to the reset itself: the warning interrupt's window.
pub const GRST_WARNING: Duration = Duration::from_millis(1);
/// The default station address.
pub const DEFAULT_MAC: [u8; 6] = [0x52, 0x54, 0x00, 0x1c, 0xe8, 0x10];
/// The PCI id for `device`.
#[must_use]
pub const fn pci_id(device: u16) -> PciId {
    PciId::new(0x8086, device)
}

/// Static model properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id: selects the MAC generation.
    pub device: u16,
    /// Station address.
    pub mac: [u8; 6],
    /// This PF's number.
    pub pf_id: u8,
    /// Valid functions bitmap.
    pub valid_functions: u32,
    /// The firmware version reported (the API from the MAC's row unless set).
    pub fw: Option<Version>,
    /// Queues (each way) and MSI-X vectors this PF owns.
    pub queues: u16,
    /// MSI-X vectors.
    pub vectors: u16,
    /// A link partner is there.
    pub partner: bool,
    /// From reset to link up.
    pub link_latency: Duration,
    /// The speed the link comes up at.
    pub speed: Speed,
    /// `PFSWR` stays set this long.
    pub reset_latency: Duration,
    /// A core/global reset keeps the device busy this long.
    pub global_reset_latency: Duration,
    /// `GL_MNG_FWSM.FW_LOADING` stays set this long after power-on.
    pub phy_fw_load: Duration,
    /// Scheduler layers (9 on E810, 5 in compatibility mode).
    pub sched_layers: u16,
    /// Leaves per queue group (`max_sibl_grp_sz` of the leaf layer).
    pub qgrp_fanout: u16,
    /// The package in the NVM.
    pub nvm_pkg: PkgVer,
    /// Every transmitted frame is also received.
    pub loopback: bool,
    /// Shadow RAM `SR_SIZE` (`1 << n` KiB).
    pub sr_size: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            device: dev_id::E810C_SFP,
            mac: DEFAULT_MAC,
            pf_id: 0,
            valid_functions: 0b11,
            fw: None,
            queues: 64,
            vectors: 32,
            partner: true,
            link_latency: Duration::from_millis(50),
            speed: Speed::G25,
            reset_latency: Duration::from_micros(200),
            global_reset_latency: Duration::from_millis(300),
            phy_fw_load: Duration::ZERO,
            sched_layers: 9,
            qgrp_fanout: 8,
            nvm_pkg: pkg::DEFAULT_VERSION,
            loopback: false,
            sr_size: 5,
        }
    }
}

impl ModelConfig {
    /// An E830 port.
    #[must_use]
    pub fn e830() -> Self {
        Self {
            device: dev_id::E830CC_SFP,
            speed: Speed::G100,
            ..Self::default()
        }
    }
    /// An E823 (generic MAC) port with a 5-layer scheduler.
    #[must_use]
    pub fn e823() -> Self {
        Self {
            device: dev_id::E823L_SFP,
            speed: Speed::G10,
            sched_layers: 5,
            ..Self::default()
        }
    }
    /// The MAC row.
    #[must_use]
    pub fn info(&self) -> MacInfo {
        MacInfo::of(mac_type(self.device).unwrap_or(MacType::E810))
    }
    /// The firmware version.
    #[must_use]
    pub fn version(&self) -> Version {
        self.fw.unwrap_or_else(|| {
            let (maj, min) = self.info().api;
            Version {
                rom_ver: 1,
                fw_build: 0x1234,
                fw_major: 1,
                fw_minor: 7,
                fw_patch: 2,
                api_major: maj,
                api_minor: min,
                api_patch: 0,
                ..Version::default()
            }
        })
    }
}

/// Device-level faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Firmware stops processing the admin queue.
    AqHang,
    /// Firmware marks the admin queue critical and stops.
    AqCritical,
    /// Fail every command with this opcode with this return code.
    Command {
        /// The opcode.
        opcode: u16,
        /// The return code.
        rc: AqRc,
    },
    /// `PFSWR` never clears.
    PfResetStuck,
    /// A global reset is in progress at power-on for this long.
    GlobalResetAtStart(Duration),
    /// Refuse the package signature this many times.
    PkgSignature(u32),
    /// Another function holds the global configuration lock for this
    /// many requests.
    GlblLockBusy(u32),
    /// Another function already loaded the package.
    PkgPreloaded,
    /// The NVM is in blank mode.
    BlankNvm,
    /// `QRX_CTRL.QENA_STAT` never follows.
    RxQueueStuck,
}

#[derive(Debug, Clone, Copy)]
struct SchedNode {
    parent: u32,
    layer: u8,
    kind: u8,
}

#[derive(Debug, Clone)]
struct TxQ {
    ctx: ice::wire::ctx::TxqCtx,
    head: u32,
    teid: u32,
    parent: u32,
}

#[derive(Debug, Clone, Copy, Default)]
struct RxQ {
    head: u32,
}

#[derive(Debug, Clone, Copy)]
struct VsiState {
    props: VsiProps,
}

/// A transmitted frame as the wire saw it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TxFrame {
    /// The queue it left on.
    pub queue: u16,
    /// Bytes (with any inserted VLAN tag).
    pub bytes: Vec<u8>,
    /// The TSO context, if any.
    pub tso: Option<TxCtx>,
    /// The command bits of its first data descriptor.
    pub cmd: TxCmd,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lock {
    Free,
    Ours,
    Done,
}

/// The model.
pub struct IceModel {
    cfg: ModelConfig,
    regs: BTreeMap<usize, u32>,
    bus: Presence,
    faults: Vec<Fault>,
    pf_reset_until: Option<Instant>,
    devstate_until: Option<Instant>,
    grst_at: Option<(Instant, u32)>,
    epoch: Instant,
    link_at: Instant,
    link_up: bool,
    lse: bool,
    event_mask: u16,
    sched: BTreeMap<u32, SchedNode>,
    next_teid: u32,
    vsis: BTreeMap<u16, VsiState>,
    next_vsi: u16,
    rules: Vec<Rule>,
    txqs: BTreeMap<u16, TxQ>,
    rxqs: BTreeMap<u16, RxQ>,
    nvm_owned: bool,
    glbl: Lock,
    glbl_busy: u32,
    pkg_sig_refusals: u32,
    downloaded: Vec<Vec<u8>>,
    active_pkg: Option<Meta>,
    nvm: Vec<u16>,
    pending: BTreeSet<u16>,
    transmitted: VecDeque<TxFrame>,
    commands: Vec<u16>,
    mbx_sent: Vec<Desc>,
    rx_missed: u64,
    max_frame: u16,
}

/// Opcode-specific completion: the descriptor to write back and response bytes.
struct Answer {
    desc: Desc,
    data: Option<Vec<u8>>,
}

impl Answer {
    fn ok(desc: Desc) -> Self {
        Self { desc, data: None }
    }
    fn data(desc: Desc, data: Vec<u8>) -> Self {
        Self {
            desc,
            data: Some(data),
        }
    }
    fn err(desc: Desc, rc: AqRc) -> Self {
        Self {
            desc: Desc {
                retval: u16::from(rc.code()),
                ..desc
            },
            data: None,
        }
    }
}

impl IceModel {
    /// A model of `cfg`, freshly powered on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut nvm = vec![0u16; (ice::wire::nvm::sr_words(cfg.sr_size)) as usize];
        nvm[usize::from(ice::wire::nvm::SR_NVM_DEV_STARTER_VER)] = 0x4028;
        nvm[usize::from(ice::wire::nvm::SR_NVM_EETRACK_LO)] = 0x5678;
        nvm[usize::from(ice::wire::nvm::SR_NVM_EETRACK_LO) + 1] = 0x8000;
        let mut m = Self {
            cfg,
            regs: BTreeMap::new(),
            bus: Presence::new(regs::BAR0_SIZE),
            faults: Vec::new(),
            pf_reset_until: None,
            devstate_until: None,
            grst_at: None,
            epoch: Instant::ZERO,
            link_at: Instant::ZERO,
            link_up: false,
            lse: false,
            event_mask: 0,
            sched: BTreeMap::new(),
            next_teid: 0x100,
            vsis: BTreeMap::new(),
            next_vsi: 3,
            rules: Vec::new(),
            txqs: BTreeMap::new(),
            rxqs: BTreeMap::new(),
            nvm_owned: false,
            glbl: Lock::Free,
            glbl_busy: 0,
            pkg_sig_refusals: 0,
            downloaded: Vec::new(),
            active_pkg: None,
            nvm,
            pending: BTreeSet::new(),
            transmitted: VecDeque::new(),
            commands: Vec::new(),
            mbx_sent: Vec::new(),
            rx_missed: 0,
            max_frame: 0,
        };
        m.power_on(Instant::ZERO);
        m.link_at = Instant::ZERO + m.cfg.link_latency;
        m
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    fn get(&self, off: usize) -> u32 {
        self.regs.get(&off).copied().unwrap_or(0)
    }
    fn set(&mut self, off: usize, v: u32) {
        self.regs.insert(off, v);
    }
    fn has(&self, f: impl Fn(&Fault) -> bool) -> bool {
        self.faults.iter().any(f)
    }

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::PkgSignature(n) => self.pkg_sig_refusals = n,
            Fault::GlblLockBusy(n) => self.glbl_busy = n,
            Fault::PkgPreloaded => {
                self.glbl = Lock::Done;
                self.active_pkg = Some(Meta {
                    ver: pkg::DEFAULT_VERSION,
                    name: name28(pkg::DEFAULT_NAME),
                    track_id: 0,
                });
            }
            Fault::GlobalResetAtStart(d) => self.devstate_until = Some(self.epoch + d),
            Fault::BlankNvm => self.set(regs::GLNVM_FLA.offset, 0),
            Fault::AqCritical => {
                let v = self.get(regs::PF_FW_ATQLEN.offset);
                self.set(regs::PF_FW_ATQLEN.offset, v | regs::CqLen::CRIT.mask());
            }
            _ => {}
        }
        self.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    /// Leave the bus.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// A register, without side effects.
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        self.get(off)
    }
    /// Opcodes executed, in order.
    #[must_use]
    pub fn commands(&self) -> &[u16] {
        &self.commands
    }
    /// The package buffers downloaded since the last reset.
    #[must_use]
    pub fn downloaded(&self) -> &[Vec<u8>] {
        &self.downloaded
    }
    /// The active package's metadata.
    #[must_use]
    pub fn active_package(&self) -> Option<Meta> {
        self.active_pkg
    }
    /// The scheduler nodes, `(teid, parent, layer, type)`.
    #[must_use]
    pub fn sched_nodes(&self) -> Vec<(u32, u32, u8, u8)> {
        self.sched
            .iter()
            .map(|(t, n)| (*t, n.parent, n.layer, n.kind))
            .collect()
    }
    /// Hardware VSI numbers in use.
    #[must_use]
    pub fn vsis(&self) -> Vec<u16> {
        self.vsis.keys().copied().collect()
    }
    /// The switch rules.
    #[must_use]
    pub fn rules(&self) -> &[Rule] {
        &self.rules
    }
    /// Tx queues firmware created, `(queue, teid, parent)`.
    #[must_use]
    pub fn tx_queues(&self) -> Vec<(u16, u32, u32)> {
        self.txqs
            .iter()
            .map(|(q, t)| (*q, t.teid, t.parent))
            .collect()
    }
    /// Frames transmitted so far.
    #[must_use]
    pub fn transmitted(&self) -> &VecDeque<TxFrame> {
        &self.transmitted
    }
    /// Take the oldest transmitted frame.
    pub fn take_transmitted(&mut self) -> Option<TxFrame> {
        self.transmitted.pop_front()
    }
    /// Frames dropped for lack of a posted buffer or a destination.
    #[must_use]
    pub const fn rx_missed(&self) -> u64 {
        self.rx_missed
    }
    /// Descriptors the PF sent on the mailbox.
    #[must_use]
    pub fn mailbox_sent(&self) -> &[Desc] {
        &self.mbx_sent
    }
    /// Is the link up right now?
    #[must_use]
    pub const fn link_up(&self) -> bool {
        self.link_up
    }

    /// Power-on (and PF reset) register values.
    fn power_on(&mut self, now: Instant) {
        let keep_fla = self.regs.get(&regs::GLNVM_FLA.offset).copied();
        self.regs.clear();
        self.set(regs::PF_FUNC_RID.offset, u32::from(self.cfg.pf_id));
        self.set(regs::GLGEN_RSTCTL.offset, 8);
        self.set(regs::GLNVM_ULD.offset, regs::RESET_DONE_MASK | (1 << 10));
        self.set(regs::GLNVM_GENS.offset, self.cfg.sr_size << 5);
        self.set(regs::GLNVM_FLA.offset, keep_fla.unwrap_or(1 << 6));
        self.set(regs::GL_PWR_MODE_CTL.offset, 1 << 30);
        self.epoch = now;
        self.reset_state();
    }

    /// What a PF reset (or a power-on) clears in the firmware's view of the PF.
    fn reset_state(&mut self) {
        self.sched.clear();
        self.vsis.clear();
        self.rules.clear();
        self.txqs.clear();
        self.rxqs.clear();
        self.pending.clear();
        self.lse = false;
        self.event_mask = 0;
        self.nvm_owned = false;
        if self.glbl == Lock::Ours {
            self.glbl = Lock::Free;
        }
        self.default_topology();
    }

    fn default_topology(&mut self) {
        self.sched.clear();
        let layers = self.cfg.sched_layers.max(3) as u8;
        let mut parent = 0xFFFF_FFFF;
        for layer in 0..layers {
            let kind = match layer {
                0 => elem_type::ROOT_PORT,
                1 => elem_type::TC,
                2 => elem_type::ENTRY_POINT,
                l if l + 1 == layers => elem_type::LEAF,
                _ => elem_type::SE_GENERIC,
            };
            let teid = self.alloc_teid();
            self.sched.insert(
                teid,
                SchedNode {
                    parent,
                    layer,
                    kind,
                },
            );
            parent = teid;
        }
    }

    fn alloc_teid(&mut self) -> u32 {
        self.next_teid += 1;
        self.next_teid
    }

    fn link_should_be_up(&self, now: Instant) -> bool {
        self.cfg.partner && now >= self.link_at && self.devstate_until.is_none_or(|d| now >= d)
    }

    /// Bring time-driven state up to `now`: resets finishing, the link
    /// coming up (with its event).
    fn advance(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        if let Some((at, kind)) = self.grst_at
            && now >= at
        {
            self.grst_at = None;
            self.power_on(at);
            self.link_up = false;
            self.link_at = at + self.cfg.global_reset_latency + self.cfg.link_latency;
            self.active_pkg = None;
            self.glbl = Lock::Free;
            self.set(regs::GLGEN_RSTAT.offset, kind << 2);
        }
        if let Some(d) = self.devstate_until
            && now >= d
        {
            self.devstate_until = None;
            self.set(regs::GLNVM_ULD.offset, regs::RESET_DONE_MASK | (1 << 10));
        }
        let up = self.link_should_be_up(now);
        if up != self.link_up {
            self.link_up = up;
            if self.lse && self.event_mask & link::event::UPDOWN == 0 {
                let s = self.link_status();
                self.post_event(
                    cx,
                    ADMINQ,
                    Desc::direct(opc::GET_LINK_STATUS).with_p8(0, self.cfg.pf_id),
                    &s.encode(),
                );
            }
        }
    }

    fn next_wake(&self) -> Option<Instant> {
        let mut w: Option<Instant> = None;
        let mut add = |t: Instant| w = Some(w.map_or(t, |x| x.min(t)));
        if !self.link_up && self.cfg.partner {
            add(self.link_at);
        }
        if let Some(d) = self.devstate_until {
            add(d);
        }
        if let Some((at, _)) = self.grst_at {
            add(at);
        }
        w
    }

    /// Change the link partner (pull or plug the cable): the link follows
    /// at once and a link status event is posted if enabled.
    pub fn set_partner(&mut self, cx: &mut Ctx, on: bool) {
        self.cfg.partner = on;
        if on {
            self.link_at = cx.now();
        }
        self.advance(cx);
    }

    fn link_status(&self) -> LinkStatus {
        LinkStatus {
            link_info: if self.link_up {
                link::LINK_UP | link::MEDIA_AVAILABLE
            } else {
                link::MEDIA_AVAILABLE
            },
            an_info: if self.link_up { link::AN_COMPLETED } else { 0 },
            max_frame_size: if self.max_frame == 0 {
                link::MAX_FRAME_SIZE
            } else {
                self.max_frame
            },
            link_speed: if self.link_up {
                self.cfg.speed.bit()
            } else {
                0
            },
            ..LinkStatus::default()
        }
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    fn raise_cause(&mut self, ctl: usize) {
        let c = regs::CauseCtl(self.get(ctl));
        if c.is_set(regs::CauseCtl::CAUSE_ENA) {
            self.pending.insert(c.get(regs::CauseCtl::MSIX_INDX) as u16);
        }
    }

    fn raise_oicr(&mut self, bits: u32) {
        let v = self.get(regs::PFINT_OICR.offset) | bits;
        self.set(regs::PFINT_OICR.offset, v);
        if bits & self.get(regs::PFINT_OICR_ENA.offset) != 0 {
            self.raise_cause(regs::PFINT_OICR_CTL.offset);
        }
    }

    /// Raise a software interrupt cause (`PFINT_OICR.SWINT`).
    pub fn raise_swint(&mut self) {
        self.raise_oicr(regs::Oicr::SWINT.mask());
    }

    // ------------------------------------------------------------------
    // Control queues
    // ------------------------------------------------------------------

    fn ring_base(&self, bal: hw::Reg<u32>, bah: hw::Reg<u32>) -> u64 {
        u64::from(self.get(bal.offset)) | (u64::from(self.get(bah.offset)) << 32)
    }

    fn ring_len(&self, len: hw::Reg<regs::CqLen>) -> Option<u32> {
        let v = regs::CqLen(self.get(len.offset));
        (v.is_set(regs::CqLen::ENABLE) && !v.is_set(regs::CqLen::CRIT))
            .then(|| v.get(regs::CqLen::LEN))
            .filter(|l| *l >= 2)
    }

    /// Post an event on `q`'s receive ring.
    fn post_event(&mut self, cx: &mut Ctx, q: CqRegs, d: Desc, data: &[u8]) -> bool {
        let Some(len) = self.ring_len(q.arqlen) else {
            return false;
        };
        let head = self.get(q.arqh.offset);
        let tail = self.get(q.arqt.offset);
        if head == tail || head >= len {
            let v = self.get(q.arqlen.offset);
            self.set(q.arqlen.offset, v | regs::CqLen::OVFL.mask());
            return false;
        }
        let base = self.ring_base(q.arqbal, q.arqbah) + u64::from(head) * DESC_SIZE as u64;
        let mut raw = [0u8; DESC_SIZE];
        cx.read(BusAddr(base), &mut raw);
        let posted = Desc::decode(&raw);
        let n = data.len().min(usize::from(posted.datalen));
        cx.write(BusAddr(posted.addr()), &data[..n]);
        let ev = Desc {
            flags: AqFlags(0)
                .with(AqFlags::DD, 1)
                .with(AqFlags::CMP, 1)
                .with(AqFlags::BUF, 1),
            datalen: n as u16,
            ..d
        };
        let mut ev = ev;
        ev.params[8..16].copy_from_slice(&posted.params[8..16]);
        cx.write(BusAddr(base), &ev.encode());
        self.set(q.arqh.offset, (head + 1) % len);
        let ctl = if q == ADMINQ {
            regs::PFINT_FW_CTL.offset
        } else {
            regs::PFINT_MBX_CTL.offset
        };
        self.raise_cause(ctl);
        true
    }

    /// A VF message to the PF on the mailbox (`ice_mbx_opc_send_msg_to_pf`).
    pub fn vf_message(&mut self, cx: &mut Ctx, vf: u16, v_opcode: u32, msg: &[u8]) -> bool {
        let d = Desc {
            cookie_high: v_opcode,
            ..Desc::direct(opc::MBX_SEND_MSG_TO_PF).with_p16(0, vf)
        };
        self.post_event(cx, MAILBOXQ, d, msg)
    }

    fn process_queue(&mut self, cx: &mut Ctx, q: CqRegs) {
        if q == ADMINQ && self.has(|f| matches!(f, Fault::AqHang | Fault::AqCritical)) {
            return;
        }
        let Some(len) = self.ring_len(q.atqlen) else {
            return;
        };
        let base = self.ring_base(q.atqbal, q.atqbah);
        let tail = self.get(q.atqt.offset);
        let mut head = self.get(q.atqh.offset);
        let mut guard = 0;
        while head != tail && head < len && tail < len && guard < len {
            guard += 1;
            let at = BusAddr(base + u64::from(head) * DESC_SIZE as u64);
            let mut raw = [0u8; DESC_SIZE];
            cx.read(at, &mut raw);
            let d = Desc::decode(&raw);
            let ans = if q == ADMINQ {
                self.execute(cx, d)
            } else {
                self.mbx_sent.push(d);
                Answer::ok(d)
            };
            let mut wb = ans.desc;
            if let Some(data) = &ans.data {
                let room = usize::from(d.datalen);
                let n = data.len().min(room);
                cx.write(BusAddr(d.addr()), &data[..n]);
                wb.datalen = n as u16;
            }
            wb.flags = wb.flags.with(AqFlags::DD, 1).with(AqFlags::CMP, 1);
            if wb.retval != 0 {
                wb.flags = wb.flags.with(AqFlags::ERR, 1);
            }
            if d.flags.is_set(AqFlags::BUF) {
                // the buffer address stays in an indirect completion
                wb.params[8..16].copy_from_slice(&d.params[8..16]);
            }
            cx.write(at, &wb.encode());
            head = (head + 1) % len;
            self.set(q.atqh.offset, head);
        }
    }

    fn read_buf(cx: &Ctx, d: &Desc) -> Vec<u8> {
        let mut v = vec![0u8; usize::from(d.datalen)];
        if d.flags.is_set(AqFlags::BUF) {
            cx.read(BusAddr(d.addr()), &mut v);
        }
        v
    }

    /// The firmware: one command.
    #[allow(clippy::too_many_lines)]
    fn execute(&mut self, cx: &mut Ctx, d: Desc) -> Answer {
        self.commands.push(d.opcode);
        if let Some(rc) = self.faults.iter().find_map(|f| match f {
            Fault::Command { opcode, rc } if *opcode == d.opcode => Some(*rc),
            _ => None,
        }) {
            return Answer::err(d, rc);
        }
        let buf = Self::read_buf(cx, &d);
        match d.opcode {
            opc::GET_VER => Answer::ok(self.cfg.version().to_desc(d)),
            opc::Q_SHUTDOWN | opc::CLEAR_PXE_MODE | opc::SET_MAC_CFG | opc::RESTART_AN => {
                if d.opcode == opc::SET_MAC_CFG {
                    self.max_frame = d.p16(0);
                }
                Answer::ok(d)
            }
            opc::CLEAR_PF_CFG => {
                self.vsis.clear();
                self.rules.clear();
                self.txqs.clear();
                Answer::ok(d)
            }
            opc::REQ_RES => self.req_res(d),
            opc::RELEASE_RES => {
                match d.p16(0) {
                    aq::res::NVM => self.nvm_owned = false,
                    aq::res::GLBL_LOCK if self.glbl == Lock::Ours => self.glbl = Lock::Free,
                    _ => {}
                }
                Answer::ok(d)
            }
            opc::LIST_DEV_CAPS | opc::LIST_FUNC_CAPS => {
                let elems = self.caps(d.opcode == opc::LIST_DEV_CAPS);
                let n = elems.len();
                let bytes: Vec<u8> = elems.iter().flat_map(Elem::encode).collect();
                if bytes.len() > usize::from(d.datalen) {
                    return Answer::err(d.with_p32(4, n as u32), AqRc::Enomem);
                }
                Answer::data(d.with_p32(4, n as u32), bytes)
            }
            opc::MANAGE_MAC_READ => {
                let mut e = vec![self.cfg.pf_id, link::MAC_ADDR_TYPE_LAN];
                e.extend_from_slice(&self.cfg.mac);
                Answer::data(d.with_p16(0, link::MAN_MAC_LAN_ADDR_VALID).with_p8(4, 1), e)
            }
            opc::GET_SW_CFG => {
                let mut b = Vec::new();
                b.extend_from_slice(
                    &SwCfgElem {
                        num: 1,
                        kind: vsi::SW_CFG_VSI,
                        swid: 0x20 + u16::from(self.cfg.pf_id),
                        func: 0,
                        is_vf: false,
                    }
                    .encode(),
                );
                b.extend_from_slice(
                    &SwCfgElem {
                        num: u16::from(self.cfg.pf_id),
                        kind: vsi::SW_CFG_PHYS_PORT,
                        swid: 0x20 + u16::from(self.cfg.pf_id),
                        func: u16::from(self.cfg.pf_id),
                        is_vf: false,
                    }
                    .encode(),
                );
                Answer::data(d.with_p16(2, 0).with_p16(4, 2), b)
            }
            opc::NVM_READ => {
                if !self.nvm_owned {
                    return Answer::err(d, AqRc::Eacces);
                }
                let (off, module, len) = ice::wire::nvm::read_args(&d);
                if module != 0
                    || (off + u32::from(len)) as usize > self.nvm.len() * 2
                    || off % 4096 + u32::from(len) > 4096
                {
                    return Answer::err(d, AqRc::Einval);
                }
                let bytes: Vec<u8> = (off..off + u32::from(len))
                    .map(|b| {
                        let w = self.nvm[(b / 2) as usize];
                        if b % 2 == 0 { w as u8 } else { (w >> 8) as u8 }
                    })
                    .collect();
                Answer::data(d, bytes)
            }
            opc::QUERY_SCHED_RES => Answer::data(d, self.sched_res()),
            opc::GET_DFLT_TOPO => self.dflt_topo(d),
            opc::DELETE_SCHED_ELEMS => self.delete_elems(d, &buf),
            opc::ADD_SCHED_ELEMS => self.add_elems(d, buf),
            opc::GET_LINK_STATUS => {
                let flags = d.p16(2) & 0x3;
                if flags == link::LSE_ENA {
                    self.lse = true;
                } else if flags == link::LSE_DIS {
                    self.lse = false;
                }
                let s = self.link_status();
                let resp = d.with_p16(2, if self.lse { link::LSE_IS_ENABLED } else { 0 });
                Answer::data(resp, s.encode().to_vec())
            }
            opc::SET_EVENT_MASK => {
                self.event_mask = d.p16(8);
                Answer::ok(d)
            }
            opc::ADD_VSI => {
                if buf.len() < vsi::PROPS_SIZE {
                    return Answer::err(d, AqRc::Einval);
                }
                let props = VsiProps::read(&buf[..]);
                if d.p16(6) & 3 != vsi::TYPE_PF {
                    return Answer::err(d, AqRc::Einval);
                }
                let num = self.next_vsi;
                self.next_vsi += 1;
                self.vsis.insert(num, VsiState { props });
                let used = self.vsis.len() as u16;
                Answer::data(
                    d.with_p16(0, num).with_p16(4, used).with_p16(6, 768 - used),
                    buf,
                )
            }
            opc::FREE_VSI => {
                let num = d.p16(0) & vsi::VSI_NUM_M;
                if self.vsis.remove(&num).is_none() {
                    return Answer::err(d, AqRc::Enoent);
                }
                self.rules.retain(|r| r.vsi() != num);
                Answer::ok(d)
            }
            opc::ADD_SW_RULES => self.add_rules(d, buf),
            opc::ADD_TXQS => self.add_txqs(d, buf),
            opc::DIS_TXQS => {
                if buf.len() < 8 {
                    return Answer::err(d, AqRc::Einval);
                }
                let q = u16::from_le_bytes([buf[6], buf[7]]);
                match self.txqs.remove(&q) {
                    Some(t) => {
                        self.sched.remove(&t.teid);
                        Answer::ok(d)
                    }
                    None => Answer::err(d, AqRc::Enoent),
                }
            }
            opc::DOWNLOAD_PKG => self.download(d, buf),
            opc::GET_PKG_INFO_LIST => Answer::data(d, self.pkg_list()),
            _ => Answer::err(d, AqRc::Esrch),
        }
    }

    fn req_res(&mut self, d: Desc) -> Answer {
        let id = d.p16(0);
        match id {
            aq::res::NVM => {
                if self.nvm_owned {
                    return Answer::err(d.with_p32(4, 1000), AqRc::Ebusy);
                }
                self.nvm_owned = true;
                Answer::ok(d.with_p32(4, d.p32(4).min(180_000)))
            }
            aq::res::GLBL_LOCK => match self.glbl {
                Lock::Done => Answer::ok(d.with_p16(12, aq::res::GLBL_DONE)),
                _ if self.glbl_busy > 0 => {
                    self.glbl_busy -= 1;
                    Answer::err(
                        d.with_p16(12, aq::res::GLBL_IN_PROG).with_p32(4, 3000),
                        AqRc::Eio,
                    )
                }
                Lock::Ours => Answer::err(
                    d.with_p16(12, aq::res::GLBL_IN_PROG).with_p32(4, 3000),
                    AqRc::Eio,
                ),
                Lock::Free => {
                    self.glbl = Lock::Ours;
                    self.downloaded.clear();
                    Answer::ok(d.with_p16(12, aq::res::GLBL_SUCCESS).with_p32(4, 5000))
                }
            },
            _ => Answer::err(d, AqRc::Einval),
        }
    }

    fn caps(&self, dev: bool) -> Vec<Elem> {
        let q = u32::from(self.cfg.queues);
        let first = if dev {
            0
        } else {
            u32::from(self.cfg.pf_id) * q
        };
        let mut v = vec![
            Elem {
                cap: caps::id::VALID_FUNCTIONS,
                number: self.cfg.valid_functions,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::RXQS,
                number: q,
                phys_id: first,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::TXQS,
                number: q,
                phys_id: first,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::MSIX,
                number: u32::from(self.cfg.vectors),
                phys_id: first,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::VSI,
                number: if dev { 768 } else { 1 },
                ..Elem::default()
            },
            Elem {
                cap: caps::id::RSS,
                number: 512,
                logical_id: 6,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::MAX_MTU,
                number: 9702,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::DCB,
                number: 1,
                logical_id: 1,
                phys_id: 8,
                ..Elem::default()
            },
            Elem {
                cap: 0x00F2,
                number: 1,
                ..Elem::default()
            },
        ];
        if !dev {
            v.retain(|e| e.cap != caps::id::VALID_FUNCTIONS);
        }
        v
    }

    fn sched_res(&self) -> Vec<u8> {
        let layers = self.cfg.sched_layers;
        let mut b = vec![0u8; sched::QUERY_RES_SIZE];
        b[0..2].copy_from_slice(&layers.to_le_bytes());
        b[2..4].copy_from_slice(&layers.to_le_bytes());
        for i in 0..usize::from(layers).min(sched::MAX_LAYERS) {
            let o = 32 + i * 32;
            b[o] = i as u8;
            let sib: u16 = if i + 1 == usize::from(layers) {
                self.cfg.qgrp_fanout
            } else {
                8
            };
            b[o + 10..o + 12].copy_from_slice(&sib.to_le_bytes());
        }
        b
    }

    fn max_children(&self, layer: u8) -> usize {
        let next = layer + 1;
        if u16::from(next) + 1 == self.cfg.sched_layers {
            usize::from(self.cfg.qgrp_fanout)
        } else {
            8
        }
    }

    fn dflt_topo(&mut self, d: Desc) -> Answer {
        // the first (TC 0) branch, root down
        let mut chain = Vec::new();
        let mut at = self
            .sched
            .iter()
            .find(|(_, n)| n.layer == 0)
            .map(|(t, _)| *t);
        while let Some(t) = at {
            chain.push(t);
            at = self
                .sched
                .iter()
                .filter(|(_, n)| n.parent == t)
                .map(|(c, _)| *c)
                .min();
        }
        let mut b = vec![0u8; sched::BRANCH_SIZE];
        b[4..6].copy_from_slice(&(chain.len() as u16).to_le_bytes());
        for (j, t) in chain.iter().enumerate() {
            let n = self.sched[t];
            let node = Node {
                parent_teid: n.parent,
                node_teid: *t,
                data: sched::Elem {
                    elem_type: n.kind,
                    ..sched::Elem::default()
                },
            };
            let o = sched::GRP_HDR_SIZE + j * sched::ELEM_DATA_SIZE;
            b[o..o + sched::ELEM_DATA_SIZE].copy_from_slice(&node.encode());
        }
        Answer::data(d.with_p8(1, 1), b)
    }

    fn delete_elems(&mut self, d: Desc, buf: &[u8]) -> Answer {
        if buf.len() < sched::GRP_HDR_SIZE + 4 {
            return Answer::err(d, AqRc::Einval);
        }
        let parent = buf.u32_at(0);
        let n = usize::from(buf.u16_at(4));
        for i in 0..n {
            let teid = buf.u32_at(8 + 4 * i);
            let Some(node) = self.sched.get(&teid).copied() else {
                return Answer::err(d, AqRc::Enoent);
            };
            if node.parent != parent
                || matches!(node.kind, elem_type::ROOT_PORT | elem_type::TC)
                || self.sched.values().any(|c| c.parent == teid)
            {
                return Answer::err(d, AqRc::Einval);
            }
            self.sched.remove(&teid);
        }
        Answer::ok(d.with_p16(2, 1))
    }

    fn add_elems(&mut self, d: Desc, mut buf: Vec<u8>) -> Answer {
        if buf.len() < sched::GRP_HDR_SIZE + sched::ELEM_DATA_SIZE {
            return Answer::err(d, AqRc::Einval);
        }
        let parent = buf.u32_at(0);
        let n = usize::from(buf.u16_at(4));
        let Some(p) = self.sched.get(&parent).copied() else {
            return Answer::err(d, AqRc::Enoent);
        };
        let layer = p.layer + 1;
        if u16::from(layer) + 1 >= self.cfg.sched_layers {
            // generic nodes stop above the leaf layer
            return Answer::err(d, AqRc::Einval);
        }
        let children = self.sched.values().filter(|c| c.parent == parent).count();
        if children + n > self.max_children(p.layer) {
            return Answer::err(d, AqRc::Enospc);
        }
        for i in 0..n {
            let o = sched::GRP_HDR_SIZE + i * sched::ELEM_DATA_SIZE;
            let e = Node::read(&buf[..], o);
            if e.data.valid_sections & sched::VALID_GENERIC_CIR_EIR == 0 {
                return Answer::err(d, AqRc::Einval);
            }
            let teid = self.alloc_teid();
            self.sched.insert(
                teid,
                SchedNode {
                    parent,
                    layer,
                    kind: e.data.elem_type,
                },
            );
            buf[o + 4..o + 8].copy_from_slice(&teid.to_le_bytes());
        }
        Answer::data(d.with_p16(2, 1), buf)
    }

    fn add_rules(&mut self, d: Desc, mut buf: Vec<u8>) -> Answer {
        let n = usize::from(d.p16(0));
        if n == 0 || buf.len() < n * vsi::RULE_SIZE {
            return Answer::err(d, AqRc::Einval);
        }
        for i in 0..n {
            let o = i * vsi::RULE_SIZE;
            let mut r = Rule::read(&buf[..], o);
            if r.recipe != vsi::LKUP_MAC
                || !self.vsis.contains_key(&r.vsi())
                || r.act & vsi::ACT_VALID_BIT == 0
            {
                return Answer::err(d, AqRc::Einval);
            }
            r.index = 0x10 + self.rules.len() as u16;
            buf[o + 12..o + 14].copy_from_slice(&r.index.to_le_bytes());
            self.rules.push(r);
        }
        Answer::data(d, buf)
    }

    fn add_txqs(&mut self, d: Desc, mut buf: Vec<u8>) -> Answer {
        if d.p8(0) != 1 || buf.len() < ice::wire::txq::ADD_ONE || buf[4] != 1 {
            return Answer::err(d, AqRc::Einval);
        }
        let a = AddedTxq::read(&buf[..]);
        let qgl = (self.cfg.sched_layers - 2) as u8;
        let Some(p) = self.sched.get(&a.parent).copied() else {
            return Answer::err(d, AqRc::Enoent);
        };
        if p.layer != qgl || a.txq_id >= self.cfg.queues || self.txqs.contains_key(&a.txq_id) {
            return Answer::err(d, AqRc::Einval);
        }
        if self.sched.values().filter(|c| c.parent == a.parent).count()
            >= usize::from(self.cfg.qgrp_fanout)
        {
            return Answer::err(d, AqRc::Enospc);
        }
        if !self.vsis.contains_key(&a.ctx.src_vsi) || a.ctx.qlen < 8 {
            return Answer::err(d, AqRc::Einval);
        }
        let teid = self.alloc_teid();
        self.sched.insert(
            teid,
            SchedNode {
                parent: a.parent,
                layer: qgl + 1,
                kind: elem_type::LEAF,
            },
        );
        self.txqs.insert(
            a.txq_id,
            TxQ {
                ctx: a.ctx,
                head: 0,
                teid,
                parent: a.parent,
            },
        );
        buf[ice::wire::txq::Q_TEID_OFFSET..ice::wire::txq::Q_TEID_OFFSET + 4]
            .copy_from_slice(&teid.to_le_bytes());
        Answer::data(d, buf)
    }

    fn download(&mut self, d: Desc, buf: Vec<u8>) -> Answer {
        if self.glbl != Lock::Ours {
            return Answer::err(d, AqRc::Eperm);
        }
        if buf.len() != ddp::BUF_SIZE || !ddp::buf_valid(&buf) || ddp::is_metadata(&buf) {
            let mut resp = vec![0u8; buf.len()];
            resp[0..4].copy_from_slice(&0x40u32.to_le_bytes());
            resp[4..8].copy_from_slice(&0xBADu32.to_le_bytes());
            return Answer {
                desc: Desc {
                    retval: u16::from(AqRc::Einval.code()),
                    ..d
                },
                data: Some(resp),
            };
        }
        if self.pkg_sig_refusals > 0 {
            self.pkg_sig_refusals -= 1;
            return Answer::err(d, AqRc::Ebadsig);
        }
        self.downloaded.push(buf);
        if d.p8(0) & 1 != 0 {
            // the last buffer: the package becomes active
            let tbl: Vec<u8> = self.downloaded.concat();
            self.active_pkg = (0..self.downloaded.len())
                .find_map(|i| {
                    let b = &tbl[i * ddp::BUF_SIZE..(i + 1) * ddp::BUF_SIZE];
                    (0..b.u16_at(0)).find_map(|s| {
                        let (ty, off, size) = ddp::section(b, s)?;
                        (ty == ddp::SID_METADATA)
                            .then(|| Meta::read(&b[off..off + size]))
                            .flatten()
                    })
                })
                .or(self.active_pkg);
            self.glbl = Lock::Done;
        }
        let mut resp = vec![0u8; ddp::BUF_SIZE];
        resp[0..8].copy_from_slice(&[0; 8]);
        Answer::data(d, resp)
    }

    fn pkg_list(&self) -> Vec<u8> {
        let nvm = PkgInfo {
            ver: self.cfg.nvm_pkg,
            name: name28(pkg::DEFAULT_NAME),
            track_id: 0xC0DE,
            is_in_nvm: true,
            is_active: self.active_pkg.is_none(),
            is_active_at_boot: true,
            is_modified: false,
        };
        let mut b = Vec::new();
        let mut entries = vec![nvm];
        if let Some(m) = self.active_pkg {
            entries.push(PkgInfo {
                ver: m.ver,
                name: m.name,
                track_id: m.track_id,
                is_in_nvm: false,
                is_active: true,
                is_active_at_boot: false,
                is_modified: false,
            });
        }
        b.extend_from_slice(&(entries.len() as u32).to_le_bytes());
        for e in entries {
            b.extend_from_slice(&e.encode());
        }
        b
    }

    // ------------------------------------------------------------------
    // LAN queues
    // ------------------------------------------------------------------

    fn process_tx(&mut self, cx: &mut Ctx, q: u16, tail: u32) {
        let Some(mut t) = self.txqs.get(&q).cloned() else {
            return;
        };
        let len = u32::from(t.ctx.qlen);
        let base = t.ctx.base << ice::wire::ctx::BASE_SHIFT;
        let mut frame: Vec<u8> = Vec::new();
        let mut tso = None;
        let mut first_cmd = None;
        while t.head != tail && tail < len {
            let at = BusAddr(base + u64::from(t.head) * 16);
            let mut raw = [0u8; 16];
            cx.read(at, &mut raw);
            let next = (t.head + 1) % len;
            match desc::tx_dtype(&raw) {
                desc::DTYPE_CTX => {
                    tso = Some(TxCtx::decode(&raw));
                    t.head = next;
                    continue;
                }
                desc::DTYPE_DATA => {}
                _ => break,
            }
            let dd = TxData::decode(&raw);
            let mut piece = vec![0u8; usize::from(dd.size)];
            cx.read(BusAddr(dd.addr), &mut piece);
            frame.extend_from_slice(&piece);
            let cmd = *first_cmd.get_or_insert(dd.cmd);
            if dd.cmd.is_set(TxCmd::EOP) {
                if cmd.is_set(TxCmd::IL2TAG1) && frame.len() >= 12 {
                    let tag = dd.l2tag1.to_be_bytes();
                    frame.splice(12..12, [0x81, 0x00, tag[0], tag[1]]);
                }
                let f = TxFrame {
                    queue: q,
                    bytes: std::mem::take(&mut frame),
                    tso: tso.take(),
                    cmd,
                };
                if self.cfg.loopback {
                    let bytes = f.bytes.clone();
                    self.inject_frame(cx, &bytes);
                }
                self.transmitted.push_back(f);
                first_cmd = None;
            }
            if dd.cmd.is_set(TxCmd::RS) {
                raw[8] = (raw[8] & 0xF0) | desc::DTYPE_DESC_DONE as u8;
                cx.write(at, &raw);
            }
            t.head = next;
        }
        self.txqs.insert(q, t);
        self.raise_cause(regs::qint_tqctl(usize::from(q)).offset);
    }

    fn rx_ctx(&self, q: u16) -> RxqCtx {
        let mut d = [0u32; 8];
        for (i, w) in d.iter_mut().enumerate() {
            *w = self.get(regs::qrx_context(i, usize::from(q)).offset);
        }
        RxqCtx::from_dwords(&d)
    }

    /// A frame arrives from the wire: switch it to a VSI by its MAC rules,
    /// write it into that VSI's first Rx queue. `false` if it was dropped
    /// (no rule, queue off, no buffer, too long).
    pub fn inject_frame(&mut self, cx: &mut Ctx, frame: &[u8]) -> bool {
        if !self.bus.is_present() || frame.len() < 14 {
            return false;
        }
        let dst: [u8; 6] = frame[0..6].try_into().unwrap_or([0; 6]);
        let Some(vsi) = self.rules.iter().find(|r| r.dst == dst).map(Rule::vsi) else {
            self.rx_missed += 1;
            return false;
        };
        let Some(v) = self.vsis.get(&vsi) else {
            self.rx_missed += 1;
            return false;
        };
        let q = v.props.q_first;
        let ctl = regs::QrxCtrl(self.get(regs::qrx_ctrl(usize::from(q)).offset));
        if !ctl.is_set(regs::QrxCtrl::QENA_STAT) {
            self.rx_missed += 1;
            return false;
        }
        let ctx = self.rx_ctx(q);
        let len = u32::from(ctx.qlen);
        let bufsz = usize::from(ctx.dbuf) << ice::wire::ctx::DBUF_SHIFT;
        if len < 8 || bufsz == 0 || frame.len() > usize::from(ctx.rxmax) {
            self.rx_missed += 1;
            return false;
        }
        let tail = self.get(regs::qrx_tail(usize::from(q)).offset) & !7;
        let mut r = self.rxqs.get(&q).copied().unwrap_or_default();
        let need = frame.len().div_ceil(bufsz) as u32;
        let avail = (tail + len - r.head) % len;
        if avail < need {
            self.rx_missed += 1;
            return false;
        }
        let base = ctx.base << ice::wire::ctx::BASE_SHIFT;
        let mut off = 0;
        let l3l4 = frame.len() >= 34 && frame[12..14] == [0x08, 0x00];
        while off < frame.len() {
            let at = BusAddr(base + u64::from(r.head) * 32);
            let mut raw = [0u8; 32];
            cx.read(at, &mut raw);
            let pkt = u64::from_le_bytes(raw[0..8].try_into().unwrap_or([0; 8]));
            let n = (frame.len() - off).min(bufsz);
            cx.write(BusAddr(pkt), &frame[off..off + n]);
            off += n;
            let mut s = RxStatus0(0).with(RxStatus0::DD, 1);
            if off == frame.len() {
                s = s.with(RxStatus0::EOF, 1);
                if l3l4 {
                    s = s.with(RxStatus0::L3L4P, 1);
                }
            }
            let wb = RxWriteback {
                rxdid: desc::RXDID_FLEX_NIC,
                ptype: if l3l4 { 23 } else { 1 },
                pkt_len: n as u16,
                status0: s,
                l2tag1: 0,
                rss_hash: 0,
            };
            cx.write(at, &wb.encode());
            r.head = (r.head + 1) % len;
        }
        self.rxqs.insert(q, r);
        self.raise_cause(regs::qint_rqctl(usize::from(q)).offset);
        true
    }

    // ------------------------------------------------------------------
    // Registers
    // ------------------------------------------------------------------

    fn read_reg(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        let now = cx.now();
        if off == regs::PFGEN_CTRL.offset {
            let busy = self.has(|f| matches!(f, Fault::PfResetStuck))
                || self.pf_reset_until.is_some_and(|u| now < u);
            return u32::from(busy);
        }
        if off == regs::GLGEN_RSTAT.offset {
            let busy = self.devstate_until.is_some_and(|u| now < u);
            return u32::from(busy) | (self.get(off) & 0xC);
        }
        if off == regs::GLNVM_ULD.offset && self.devstate_until.is_some_and(|u| now < u) {
            return 0;
        }
        if off == regs::GL_MNG_FWSM.offset {
            return if now < self.epoch + self.cfg.phy_fw_load {
                regs::MngFwsm::FW_LOADING.mask()
            } else {
                0
            };
        }
        if off == ADMINQ.atqlen.offset && self.has(|f| matches!(f, Fault::AqCritical)) {
            return self.get(off) | regs::CqLen::CRIT.mask();
        }
        if off == regs::PFINT_OICR.offset {
            let v = self.get(off);
            self.set(off, 0);
            return v;
        }
        self.get(off)
    }

    fn write_reg(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let now = cx.now();
        match off {
            o if o == regs::PFGEN_CTRL.offset => {
                if v & 1 != 0 {
                    self.pf_reset_until = Some(now + self.cfg.reset_latency);
                    let keep_link = self.link_up;
                    let epoch = self.epoch;
                    self.power_on(epoch);
                    self.link_up = keep_link;
                }
            }
            o if o == regs::GLGEN_RTRIG.offset => {
                if v & 3 != 0 && self.grst_at.is_none() {
                    // the warning first (PFINT_OICR.GRST), the reset a moment later
                    let kind = if v & 2 != 0 { 2 } else { 1 };
                    let at = now + GRST_WARNING;
                    self.set(regs::GLGEN_RSTAT.offset, kind << 2);
                    self.raise_oicr(regs::Oicr::GRST.mask());
                    self.grst_at = Some((at, kind));
                    self.devstate_until = Some(at + self.cfg.global_reset_latency);
                }
            }
            o if o == ADMINQ.atqt.offset => {
                self.set(o, v);
                self.process_queue(cx, ADMINQ);
            }
            o if o == MAILBOXQ.atqt.offset => {
                self.set(o, v);
                self.process_queue(cx, MAILBOXQ);
            }
            o if o == ADMINQ.atqlen.offset
                || o == ADMINQ.arqlen.offset
                || o == MAILBOXQ.atqlen.offset
                || o == MAILBOXQ.arqlen.offset =>
            {
                // critical stays once firmware set it (AqCritical)
                let crit = self.get(o) & regs::CqLen::CRIT.mask();
                self.set(
                    o,
                    v | if v & regs::CqLen::ENABLE.mask() != 0 {
                        crit
                    } else {
                        0
                    },
                );
            }
            o if o == ADMINQ.atqh.offset
                || o == ADMINQ.arqh.offset
                || o == MAILBOXQ.atqh.offset
                || o == MAILBOXQ.arqh.offset =>
            {
                self.set(o, v & regs::CQ_HEAD_MASK);
            }
            o if (regs::QTX_COMM_DBELL.offset
                ..regs::QTX_COMM_DBELL.offset + 4 * regs::MAX_TX_QUEUES)
                .contains(&o) =>
            {
                self.set(o, v);
                self.process_tx(cx, ((o - regs::QTX_COMM_DBELL.offset) / 4) as u16, v);
            }
            o if (regs::QRX_CTRL.offset..regs::QRX_CTRL.offset + 4 * regs::MAX_RX_QUEUES)
                .contains(&o) =>
            {
                let q = ((o - regs::QRX_CTRL.offset) / 4) as u16;
                let req = v & 1 != 0;
                let stuck = self.has(|f| matches!(f, Fault::RxQueueStuck));
                let stat = if stuck {
                    self.get(o) & 4
                } else if req {
                    4
                } else {
                    0
                };
                if req && stat != 0 && self.get(o) & 4 == 0 {
                    self.rxqs.insert(q, RxQ { head: 0 });
                }
                self.set(o, (v & 1) | stat);
            }
            o if (regs::GLINT_DYN_CTL.offset
                ..regs::GLINT_DYN_CTL.offset + 4 * regs::MAX_VECTORS)
                .contains(&o) =>
            {
                let vec = ((o - regs::GLINT_DYN_CTL.offset) / 4) as u16;
                let d = regs::DynCtl(v);
                let mut cur = regs::DynCtl(self.get(o));
                if !d.is_set(regs::DynCtl::INTENA_MSK) {
                    cur = cur.with(regs::DynCtl::INTENA, d.get(regs::DynCtl::INTENA));
                }
                if d.is_set(regs::DynCtl::CLEARPBA) {
                    self.pending.remove(&vec);
                }
                if d.is_set(regs::DynCtl::SWINT_TRIG) {
                    self.pending.insert(vec);
                }
                self.set(o, cur.0);
            }
            _ => self.set(off, v),
        }
    }
}

/// A name in a 28-byte field.
#[must_use]
pub fn name28(s: &[u8]) -> [u8; 28] {
    let mut n = [0u8; 28];
    let k = s.len().min(28);
    n[..k].copy_from_slice(&s[..k]);
    n
}

impl DwordRegs for IceModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        self.read_reg(cx, offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.write_reg(cx, offset, value);
    }
}

impl Device for IceModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        self.advance(cx);
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        self.advance(cx);
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if self.bus.is_present() {
            self.advance(cx);
        }
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        !self.asserted_vectors().is_empty()
    }

    /// Vectors with a pending cause and `GLINT_DYN_CTL.INTENA`.
    fn asserted_vectors(&self) -> Vec<u16> {
        if !self.bus.is_present() {
            return Vec::new();
        }
        self.pending
            .iter()
            .copied()
            .filter(|v| {
                regs::DynCtl(self.get(regs::glint_dyn_ctl(usize::from(*v)).offset))
                    .is_set(regs::DynCtl::INTENA)
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_topology_has_every_layer() {
        let m = IceModel::new(ModelConfig::default());
        let nodes = m.sched_nodes();
        assert_eq!(nodes.len(), 9);
        assert_eq!(nodes.iter().filter(|n| n.3 == elem_type::LEAF).count(), 1);
        let e = IceModel::new(ModelConfig::e823());
        assert_eq!(e.sched_nodes().len(), 5);
    }

    #[test]
    fn packages_parse_under_the_drivers_codec() {
        let p = pkg::default_package();
        let parsed = ddp::Package::parse(&p).unwrap();
        let (_, meta) = parsed.info(ddp::seg_type::ICE_E810).unwrap();
        assert_eq!(meta.ver, pkg::DEFAULT_VERSION);
        assert_eq!(
            parsed
                .plan(ddp::seg_type::ICE_E810, ddp::sign_type::RSA2K)
                .unwrap()
                .count(),
            4
        );
        let s = pkg::signed(pkg::DEFAULT_VERSION, 3);
        let parsed = ddp::Package::parse(&s).unwrap();
        let hunks: Vec<_> = parsed
            .plan(ddp::seg_type::ICE_E810, ddp::sign_type::RSA2K)
            .unwrap()
            .collect();
        assert_eq!(hunks.iter().filter(|h| h.last).count(), 1);
        assert_eq!(hunks.len(), 2 + 4);
    }
}
