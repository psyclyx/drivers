//! # pure-dwc3-model
//!
//! A software Synopsys DWC_usb3 controller implementing [`sim::Device`],
//! with a virtual USB host on the other end of the cable:
//!
//! * identification and synthesis parameters (`GSNPSID`, `VER_NUMBER`,
//!   `GHWPARAMS0..9` from [`ModelConfig`]);
//! * the core soft reset (`DCTL.CSFTRST` self-clears after
//!   [`ModelConfig::soft_reset_latency`], resetting the device block) and
//!   `GCTL.CORESOFTRESET`; `GCTL.PRTCAPDIR` reflected in `GSTS.CURMOD`;
//! * Run/Stop: `DSTS.DEVCTRLHLT` clears after
//!   [`ModelConfig::run_stop_latency`]; it sets on stop only once every
//!   event has been acknowledged (the databook rule Linux relies on);
//! * the event buffer with the `GEVNTCOUNT` handshake: events written into
//!   bus memory at `GEVNTADR`, the count added, the host's write
//!   subtracted, `GEVNTSIZ.INTMASK` gating the interrupt, `EHB`;
//! * device endpoint commands (`DEPSTARTCFG`, Set Endpoint Configuration,
//!   Set Transfer Resource, Start/Update/End Transfer with resource
//!   indices and the End Transfer Command Complete event, Set/Clear
//!   Stall), with an optional `CMDACT` latency, and `DGCMD`;
//! * TRB processing from caller memory: Link TRBs, `HWO` hand-back, the
//!   size write-back, chained TRBs, short packets skipping the rest of a
//!   chain (leaving `HWO` set, as the real core does), IOC / short events;
//!   an endpoint only looks at TRBs again after Start or Update Transfer;
//! * the host on the cable ([`Dwc3Model::attach`]): bus reset and Connect
//!   Done at the configured speed, control transfers through SETUP / DATA /
//!   STATUS with XferNotReady events and STALL handshakes, bulk OUT and IN
//!   transfers; results in [`Dwc3Model::results`];
//! * the xHCI register window (`0x0..0x8000`) is a [`xhci_model::XhciModel`]
//!   for host role;
//! * faults ([`Fault`]) and surprise removal ([`Dwc3Model::vanish`]).
//!
//! It decodes with the driver's `regs` and `wire` but its behaviour is
//! written here, from the databook's side.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use dwc3::regs::{
    self as r, DCFG, DCTL, DEVTEN, DGCMD, DSTS, Dctl, Depcmd, Devten, GCTL, GEVNTADRHI, GEVNTADRLO,
    GEVNTCOUNT, GEVNTSIZ, GSNPSID, GSTS, Gctl, VER_NUMBER, VER_TYPE,
};
use dwc3::wire::cmd::{
    DEPCMD_CLEARSTALL, DEPCMD_DEPSTARTCFG, DEPCMD_ENDTRANSFER, DEPCMD_GETEPSTATE,
    DEPCMD_SETEPCONFIG, DEPCMD_SETSTALL, DEPCMD_SETTRANSFRESOURCE, DEPCMD_STARTTRANSFER,
    DEPCMD_UPDATETRANSFER,
};
use dwc3::wire::event::{
    DEPEVT_STATUS_CONTROL_DATA, DEPEVT_STATUS_CONTROL_STATUS, DEPEVT_STATUS_IOC,
    DEPEVT_STATUS_SHORT, DepEvt, DevEvent, DevEvt, EpEvent, Event, LinkState,
};
use dwc3::wire::trb::{TRB_SIZE, Trb, TrbCtrl, TrbType};
use hw::pci::{PciId, vendor};
use hw::{BusAddr, Instant};
use sim::pci::ConfigBytes;
use sim::{Bus, Ctx, Device, Presence, Width};
use usb::wire::ch9::{SetupPacket, Speed};

/// The default GHWPARAMS: a dual-role DWC_usb3 with 64-bit buses, one
/// interrupter, clock gating, a Gen1 SuperSpeed PHY and a UTMI+ HS PHY,
/// 16 physical endpoints (8 IN), RAM2 of 0x800 words.
pub const HWPARAMS: [u32; 10] = [
    0x4000_4002,
    0x0100_8000,
    0,
    0x0021_0005,
    0,
    0,
    0,
    0x0800_0400,
    0,
    0,
];

/// What the controller is and how fast it reacts.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// `GSNPSID` (default DWC_usb3 3.30a, `0x5533330a`).
    pub snpsid: u32,
    /// `VER_NUMBER` (DWC_usb31/32).
    pub ver_number: u32,
    /// `VER_TYPE` (DWC_usb31/32).
    pub ver_type: u32,
    /// `GHWPARAMS0..9`.
    pub hwparams: [u32; 10],
    /// PCI device id (Intel; default Tiger Lake `0x9a15`).
    pub device_id: u16,
    /// `DCTL.CSFTRST` to self-clear.
    pub soft_reset_latency: Duration,
    /// `DSTS.DEVCTRLHLT` to follow Run/Stop.
    pub run_stop_latency: Duration,
    /// `DEPCMD.CMDACT` to clear after a command.
    pub cmd_latency: Duration,
    /// Run/Stop to the host's bus reset (when attached).
    pub connect_latency: Duration,
    /// The xHCI window's model.
    pub xhci: xhci_model::ModelConfig,
}

impl Default for ModelConfig {
    fn default() -> Self {
        let xhci = xhci_model::ModelConfig {
            usb2_ports: 1,
            usb3_ports: 1,
            ..xhci_model::ModelConfig::default()
        };
        Self {
            snpsid: 0x5533_330a,
            ver_number: 0,
            ver_type: 0,
            hwparams: HWPARAMS,
            device_id: 0x9a15,
            soft_reset_latency: Duration::from_micros(3),
            run_stop_latency: Duration::from_micros(500),
            cmd_latency: Duration::ZERO,
            connect_latency: Duration::from_micros(100),
            xhci,
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `DCTL.CSFTRST` never clears.
    SoftResetStuck,
    /// `DSTS.DEVCTRLHLT` never clears after Run/Stop.
    NeverRuns,
    /// `DSTS.DEVCTRLHLT` never sets after Run/Stop is cleared.
    NeverHalts,
    /// Commands on this physical endpoint never clear `CMDACT`.
    StuckCommand(u8),
    /// The next command on this physical endpoint completes with this status.
    CommandStatus(u8, u8),
    /// `GEVNTCOUNT` reads beyond the buffer.
    CountOverflow,
}

/// The host's view of a finished transfer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HostResult {
    /// A control transfer: the IN data (empty for OUT/no data), or `None`
    /// if the device stalled.
    Control(Option<Vec<u8>>),
    /// A bulk OUT transfer: bytes the device took.
    BulkOut {
        /// Physical endpoint.
        ep: u8,
        /// Bytes sent.
        sent: usize,
    },
    /// A bulk IN transfer.
    BulkIn {
        /// Physical endpoint.
        ep: u8,
        /// The bytes read.
        data: Vec<u8>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    Setup,
    Data,
    Status,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum HostOp {
    Control {
        setup: SetupPacket,
        out: Vec<u8>,
        stage: Stage,
        got: Vec<u8>,
        nrdy: bool,
    },
    BulkOut {
        ep: u8,
        data: Vec<u8>,
        sent: usize,
        zlp: bool,
    },
    BulkIn {
        ep: u8,
        got: Vec<u8>,
    },
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Ep {
    configured: bool,
    kind: u8,
    mps: u16,
    nrdy_en: bool,
    started: bool,
    armed: bool,
    trb: u64,
    partial: u32,
    resource: u8,
    stalled: bool,
    busy_until: Option<Instant>,
    stuck: bool,
    reg: u32,
    params: [u32; 3],
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Core soft resets (`DCTL.CSFTRST`).
    pub soft_resets: u64,
    /// Endpoint commands executed.
    pub commands: u64,
    /// Events written.
    pub events: u64,
    /// Events dropped for lack of room.
    pub dropped: u64,
    /// Generic commands.
    pub generic_commands: u64,
    /// SETUP packets delivered.
    pub setups: u64,
}

/// The controller.
#[derive(Debug)]
pub struct Dwc3Model {
    cfg: ModelConfig,
    faults: Vec<Fault>,
    /// Counters.
    pub stats: Stats,
    /// Every endpoint command as `(physical ep, command type, params)`.
    pub commands: Vec<(u8, u32, [u32; 3])>,
    /// Every generic command as `(command, parameter)`.
    pub generic: Vec<(u32, u32)>,
    regs: Vec<u32>,
    xhci: xhci_model::XhciModel,
    reset_until: Option<Instant>,
    running: bool,
    halted: bool,
    halt_at: Option<Instant>,
    ev_wpos: u32,
    ev_count: u32,
    ev_ehb: bool,
    eps: [Ep; 32],
    cable: Option<Speed>,
    connected: bool,
    connect_at: Option<Instant>,
    speed_code: u32,
    link: LinkState,
    ops: VecDeque<HostOp>,
    results: VecDeque<HostResult>,
    next_resource: u8,
    bus: Presence,
}

const BASE: usize = 0xc000;

fn depcmd_ep(offset: usize) -> Option<(u8, usize)> {
    if (r::DEPCMDPAR2.offset..r::DEPCMDPAR2.offset + 32 * 0x10).contains(&offset) {
        let rel = offset - r::DEPCMDPAR2.offset;
        Some(((rel / 0x10) as u8, rel % 0x10))
    } else {
        None
    }
}

impl Dwc3Model {
    /// A controller after power-on, the device block halted.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let xhci = xhci_model::XhciModel::new(cfg.xhci.clone());
        let mut m = Self {
            faults: Vec::new(),
            stats: Stats::default(),
            commands: Vec::new(),
            generic: Vec::new(),
            regs: vec![0; (r::REGS_SIZE - BASE) / 4],
            xhci,
            reset_until: None,
            running: false,
            halted: true,
            halt_at: None,
            ev_wpos: 0,
            ev_count: 0,
            ev_ehb: false,
            eps: [Ep::default(); 32],
            cable: None,
            connected: false,
            connect_at: None,
            speed_code: r::SPEED_SUPER,
            link: LinkState::SsDisabled,
            ops: VecDeque::new(),
            results: VecDeque::new(),
            next_resource: 1,
            bus: Presence::new(r::REGS_SIZE),
            cfg,
        };
        m.set(GCTL.offset, 0x0000_3000);
        m.set(r::GUSB2PHYCFG.offset, 0x0000_2540);
        m.set(r::GUSB3PIPECTL.offset, 0x0102_0002);
        m.set(r::GRXTHRCFG.offset, 0);
        m.device_reset();
        m
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject `f`.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    /// Surprise removal: every read is all ones from now on.
    pub fn vanish(&mut self) {
        self.bus.vanish();
        self.xhci.vanish();
    }
    /// The embedded xHCI.
    #[must_use]
    pub fn xhci(&self) -> &xhci_model::XhciModel {
        &self.xhci
    }
    /// The embedded xHCI, mutably (to attach devices in host role).
    pub fn xhci_mut(&mut self) -> &mut xhci_model::XhciModel {
        &mut self.xhci
    }
    /// A register's raw value (tests).
    #[must_use]
    pub fn reg(&self, offset: usize) -> u32 {
        self.get(offset)
    }
    /// Is Run/Stop set and the device controller running?
    #[must_use]
    pub const fn is_running(&self) -> bool {
        self.running && !self.halted
    }
    /// Is the bus connected (reset and Connect Done delivered)?
    #[must_use]
    pub const fn is_connected(&self) -> bool {
        self.connected
    }
    /// Events written and not yet acknowledged, in bytes.
    #[must_use]
    pub const fn event_count(&self) -> u32 {
        self.ev_count
    }
    /// The device address in `DCFG`.
    #[must_use]
    pub fn address(&self) -> u8 {
        ((self.get(DCFG.offset) >> 3) & 0x7f) as u8
    }
    /// Is physical endpoint `ep` stalled?
    #[must_use]
    pub fn stalled(&self, ep: u8) -> bool {
        self.eps[usize::from(ep & 31)].stalled
    }
    /// Is a transfer started on physical endpoint `ep`?
    #[must_use]
    pub fn started(&self, ep: u8) -> bool {
        self.eps[usize::from(ep & 31)].started
    }
    /// Host transfers still in progress.
    #[must_use]
    pub fn pending_ops(&self) -> usize {
        self.ops.len()
    }
    /// Take the next finished host transfer.
    pub fn take_result(&mut self) -> Option<HostResult> {
        self.results.pop_front()
    }
    /// Finished host transfers not yet taken.
    #[must_use]
    pub fn results(&self) -> &VecDeque<HostResult> {
        &self.results
    }

    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    fn idx(offset: usize) -> Option<usize> {
        (BASE..r::REGS_SIZE)
            .contains(&offset)
            .then(|| (offset - BASE) / 4)
    }
    fn get(&self, offset: usize) -> u32 {
        Self::idx(offset).map_or(0, |i| self.regs[i])
    }
    fn set(&mut self, offset: usize, v: u32) {
        if let Some(i) = Self::idx(offset) {
            self.regs[i] = v;
        }
    }

    // ---- the cable ------------------------------------------------------

    /// Plug a host in at `speed`: once Run/Stop is set it resets the bus
    /// and Connect Done follows.
    pub fn attach(&mut self, speed: Speed, now: Instant) {
        self.cable = Some(speed);
        if self.is_running() && !self.connected {
            self.connect_at = Some(now + self.cfg.connect_latency);
        }
    }

    /// Unplug: a Disconnect event; host transfers in progress are dropped.
    pub fn detach(&mut self, cx: &mut Ctx) {
        self.cable = None;
        self.ops.clear();
        if self.connected {
            self.connected = false;
            self.link = LinkState::RxDetect;
            self.device_event(cx, DevEvent::Disconnect, 0);
        }
    }

    /// A bus reset from the host (and Connect Done again).
    pub fn bus_reset(&mut self, cx: &mut Ctx) {
        self.ops.clear();
        if self.is_running() && self.cable.is_some() {
            self.do_connect(cx);
        }
    }

    /// A link state change the host causes (suspend `U3`, resume `U0`).
    pub fn link_change(&mut self, cx: &mut Ctx, state: LinkState) {
        self.link = state;
        let ev = if state == LinkState::U3 {
            DevEvent::Suspend
        } else {
            DevEvent::LinkStatusChange
        };
        self.device_event(cx, ev, u16::from(state.raw()));
    }

    /// The host issues a control transfer: `setup`, then `out` as the OUT
    /// data stage (ignored for IN requests).
    pub fn control(&mut self, setup: SetupPacket, out: &[u8]) {
        self.ops.push_back(HostOp::Control {
            setup,
            out: out.to_vec(),
            stage: Stage::Setup,
            got: Vec::new(),
            nrdy: false,
        });
    }

    /// The host sends `data` to OUT physical endpoint `ep` (a zero-length
    /// packet after a whole number of packets when `zlp`).
    pub fn bulk_out(&mut self, ep: u8, data: &[u8], zlp: bool) {
        self.ops.push_back(HostOp::BulkOut {
            ep,
            data: data.to_vec(),
            sent: 0,
            zlp,
        });
    }

    /// The host reads one transfer from IN physical endpoint `ep`.
    pub fn bulk_in(&mut self, ep: u8) {
        self.ops.push_back(HostOp::BulkIn {
            ep,
            got: Vec::new(),
        });
    }

    // ---- events ----------------------------------------------------------

    fn push_event(&mut self, bus: &mut Bus, ev: Event) {
        let lo = self.get(GEVNTADRLO.offset);
        let hi = self.get(GEVNTADRHI.offset);
        let size = self.get(GEVNTSIZ.offset) & 0xffff;
        let addr = u64::from(lo) | (u64::from(hi) << 32);
        if size < 4 || addr == 0 {
            self.stats.dropped += 1;
            return;
        }
        if self.ev_count + 4 > size {
            self.stats.dropped += 1;
            return;
        }
        bus.write_u32_le(BusAddr(addr + u64::from(self.ev_wpos)), ev.encode());
        self.ev_wpos = (self.ev_wpos + 4) % size;
        self.ev_count += 4;
        self.stats.events += 1;
    }

    fn device_event(&mut self, cx: &mut Ctx, kind: DevEvent, info: u16) {
        let en = Devten(self.get(DEVTEN.offset));
        let on = match kind {
            DevEvent::Disconnect => en.is_set(Devten::DISCONNEVTEN),
            DevEvent::Reset => en.is_set(Devten::USBRSTEN),
            DevEvent::ConnectDone => en.is_set(Devten::CONNECTDONEEN),
            DevEvent::LinkStatusChange => en.is_set(Devten::ULSTCNGEN),
            DevEvent::Wakeup => en.is_set(Devten::WKUPEVTEN),
            DevEvent::Suspend => en.is_set(Devten::U3L2L1SUSPEN),
            _ => true,
        };
        if on {
            self.push_event(cx, Event::Device(DevEvt { kind, info }));
        }
    }

    fn ep_event(&mut self, bus: &mut Bus, ep: u8, kind: EpEvent, status: u8, param: u16) {
        self.push_event(
            bus,
            Event::Endpoint(DepEvt {
                ep,
                kind,
                status,
                param,
            }),
        );
    }

    // ---- reset and run/stop ---------------------------------------------

    /// What `DCTL.CSFTRST` resets: the device block.
    fn device_reset(&mut self) {
        self.set(DCFG.offset, 0x0008_0804);
        self.set(DCTL.offset, 0x00f0_0000);
        self.set(DEVTEN.offset, 0);
        self.set(r::DALEPENA.offset, 0);
        for ep in &mut self.eps {
            *ep = Ep::default();
        }
        self.running = false;
        self.halted = true;
        self.halt_at = None;
        self.connected = false;
        self.connect_at = None;
        self.link = LinkState::SsDisabled;
    }

    fn do_connect(&mut self, cx: &mut Ctx) {
        let Some(speed) = self.cable else { return };
        self.connected = true;
        self.speed_code = match speed {
            Speed::SuperPlus => r::SPEED_SUPER_PLUS,
            Speed::Super => r::SPEED_SUPER,
            Speed::High => r::SPEED_HIGH,
            Speed::Full | Speed::Low => r::SPEED_FULL,
        };
        self.link = LinkState::U0;
        // A bus reset aborts every transfer and clears every stall.
        for ep in &mut self.eps {
            ep.stalled = false;
        }
        self.device_event(cx, DevEvent::Reset, 0);
        self.device_event(cx, DevEvent::ConnectDone, 0);
    }

    fn timers(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        let mut next: Option<Instant> = None;
        let mut want = |t: Instant| next = Some(next.map_or(t, |n: Instant| n.min(t)));
        if let Some(t) = self.reset_until {
            if now >= t && !self.has(Fault::SoftResetStuck) {
                self.reset_until = None;
                let d = self.get(DCTL.offset) & !(1 << 30);
                self.set(DCTL.offset, d);
            } else if now < t {
                want(t);
            }
        }
        if let Some(t) = self.halt_at {
            if now >= t {
                if self.running {
                    if !self.has(Fault::NeverRuns) {
                        self.halt_at = None;
                        self.halted = false;
                        if self.cable.is_some() && !self.connected {
                            self.connect_at = Some(now + self.cfg.connect_latency);
                        }
                    }
                } else if self.ev_count == 0 && !self.has(Fault::NeverHalts) {
                    self.halt_at = None;
                    self.halted = true;
                }
            } else {
                want(t);
            }
        }
        if let Some(t) = self.connect_at {
            if now >= t {
                self.connect_at = None;
                if self.is_running() && self.cable.is_some() && !self.connected {
                    self.do_connect(cx);
                }
            } else {
                want(t);
            }
        }
        for ep in &mut self.eps {
            if let Some(t) = ep.busy_until {
                if now >= t {
                    ep.busy_until = None;
                } else {
                    want(t);
                }
            }
        }
        next
    }

    // ---- commands --------------------------------------------------------

    fn command(&mut self, cx: &mut Ctx, ep: u8, cmd: Depcmd) {
        let i = usize::from(ep);
        let kind = cmd.get(Depcmd::CMD);
        let params = self.eps[i].params;
        self.stats.commands += 1;
        self.commands.push((ep, kind, params));
        let mut status = 0u32;
        let mut param_out = cmd.get(Depcmd::PARAM);
        match kind {
            DEPCMD_DEPSTARTCFG => {
                if cmd.get(Depcmd::PARAM) == 0 {
                    self.next_resource = 1;
                }
            }
            DEPCMD_SETEPCONFIG => {
                let e = &mut self.eps[i];
                e.configured = true;
                e.kind = ((params[0] >> 1) & 3) as u8;
                e.mps = ((params[0] >> 3) & 0x7ff) as u16;
                e.nrdy_en = params[1] & (1 << 10) != 0;
            }
            DEPCMD_SETTRANSFRESOURCE | DEPCMD_GETEPSTATE => {}
            DEPCMD_STARTTRANSFER => {
                if self.eps[i].started {
                    status = 1; // No Resource: a transfer is active.
                } else {
                    let e = &mut self.eps[i];
                    e.started = true;
                    e.armed = true;
                    e.trb = (u64::from(params[0]) << 32) | u64::from(params[1]);
                    e.partial = 0;
                    e.resource = self.next_resource & 0x7f;
                    self.next_resource = self.next_resource.wrapping_add(1).max(1);
                    param_out = u32::from(self.eps[i].resource);
                }
            }
            DEPCMD_UPDATETRANSFER => {
                if self.eps[i].started {
                    self.eps[i].armed = true;
                }
            }
            DEPCMD_ENDTRANSFER => {
                let e = &mut self.eps[i];
                e.started = false;
                e.armed = false;
                e.partial = 0;
                if cmd.is_set(Depcmd::CMDIOC) {
                    self.ep_event(
                        cx,
                        ep,
                        EpEvent::CmdComplete,
                        0,
                        (DEPCMD_ENDTRANSFER << 8) as u16,
                    );
                }
            }
            DEPCMD_SETSTALL => {
                self.eps[i].stalled = true;
                if ep <= 1 {
                    self.stall_control();
                }
            }
            DEPCMD_CLEARSTALL => self.eps[i].stalled = false,
            _ => status = 0xf,
        }
        if let Some(pos) = self
            .faults
            .iter()
            .position(|f| matches!(f, Fault::CommandStatus(e, _) if *e == ep))
            && let Fault::CommandStatus(_, s) = self.faults.remove(pos)
        {
            status = u32::from(s);
            if kind == DEPCMD_STARTTRANSFER {
                self.eps[i].started = false;
                self.eps[i].armed = false;
            }
        }
        let e = &mut self.eps[i];
        e.reg = Depcmd(0)
            .with(Depcmd::CMD, kind)
            .with(Depcmd::STATUS, status)
            .with(Depcmd::PARAM, param_out)
            .0;
        if cmd.is_set(Depcmd::CMDACT) {
            if self.faults.contains(&Fault::StuckCommand(ep)) {
                e.stuck = true;
            } else if !self.cfg.cmd_latency.is_zero() {
                e.busy_until = Some(cx.now() + self.cfg.cmd_latency);
            }
        }
    }

    /// ep0 stalled while a control transfer is past its SETUP: the host
    /// sees STALL.
    fn stall_control(&mut self) {
        if let Some(HostOp::Control { stage, .. }) = self.ops.front()
            && *stage != Stage::Setup
        {
            self.ops.pop_front();
            self.results.push_back(HostResult::Control(None));
        }
    }

    // ---- TRB processing --------------------------------------------------

    /// The TRB the endpoint points at, following Link TRBs, if the
    /// controller owns it.
    fn fetch(&mut self, bus: &Bus, ep: u8) -> Option<(u64, Trb)> {
        let i = usize::from(ep);
        for _ in 0..3 {
            let a = self.eps[i].trb;
            let mut b = [0u8; TRB_SIZE];
            bus.read(BusAddr(a), &mut b);
            let t = Trb::from_bytes(&b);
            if !t.hwo() {
                return None;
            }
            if t.kind() == Some(TrbType::Link) {
                self.eps[i].trb = t.addr();
                continue;
            }
            return Some((a, t));
        }
        None
    }

    /// Write back a finished TRB: bytes not moved, status, `HWO` clear.
    fn retire(bus: &mut Bus, addr: u64, t: &Trb, remaining: u32, sts: u32) {
        let size = (remaining & 0x00ff_ffff) | ((t.size.0 >> 24) & 3) << 24 | (sts << 28);
        bus.write_u32_le(BusAddr(addr + 8), size);
        bus.write_u32_le(BusAddr(addr + 12), t.ctrl.without(TrbCtrl::HWO).0);
    }

    fn progress(&mut self, cx: &mut Ctx) {
        for _ in 0..64 {
            if !self.is_running() || !self.connected {
                return;
            }
            let Some(op) = self.ops.pop_front() else {
                return;
            };
            if let Some(op) = self.step(cx, op) {
                self.ops.push_front(op);
                return;
            }
        }
    }

    /// Advance one host operation; `Some` if it is still waiting.
    fn step(&mut self, cx: &mut Ctx, op: HostOp) -> Option<HostOp> {
        match op {
            HostOp::Control {
                setup,
                out,
                stage,
                got,
                nrdy,
            } => self.step_control(cx, setup, &out, stage, got, nrdy),
            HostOp::BulkOut {
                ep,
                data,
                sent,
                zlp,
            } => self.step_out(cx, ep, data, sent, zlp),
            HostOp::BulkIn { ep, got } => self.step_in(cx, ep, got),
        }
    }

    fn ready(&self, ep: u8) -> bool {
        let e = &self.eps[usize::from(ep)];
        e.started && e.armed && e.busy_until.is_none() && !e.stuck
    }

    #[allow(clippy::too_many_lines)]
    fn step_control(
        &mut self,
        cx: &mut Ctx,
        setup: SetupPacket,
        out: &[u8],
        stage: Stage,
        mut got: Vec<u8>,
        nrdy: bool,
    ) -> Option<HostOp> {
        let keep = |stage, got, nrdy| {
            Some(HostOp::Control {
                setup,
                out: out.to_vec(),
                stage,
                got,
                nrdy,
            })
        };
        match stage {
            Stage::Setup => {
                if !self.ready(0) {
                    return keep(stage, got, nrdy);
                }
                let Some((a, t)) = self.fetch(cx, 0) else {
                    return keep(stage, got, nrdy);
                };
                if t.kind() != Some(TrbType::ControlSetup) {
                    return keep(stage, got, nrdy);
                }
                // The SETUP lands at the TRB's buffer (Linux points it at
                // the TRB itself), then the TRB is written back.
                cx.write(BusAddr(t.addr()), &setup.to_bytes());
                Self::retire(cx, a, &t, t.length().saturating_sub(8), 0);
                self.eps[0].stalled = false;
                self.eps[1].stalled = false;
                let e = &mut self.eps[0];
                e.started = false;
                e.armed = false;
                self.stats.setups += 1;
                self.ep_event(cx, 0, EpEvent::XferComplete, 0, 0);
                let next = if setup.length == 0 {
                    Stage::Status
                } else {
                    Stage::Data
                };
                keep(next, got, false)
            }
            Stage::Data => {
                let ep = u8::from(setup.is_in());
                if !self.ready(ep) || self.fetch(cx, ep).is_none() {
                    if !nrdy {
                        self.ep_event(cx, ep, EpEvent::XferNotReady, DEPEVT_STATUS_CONTROL_DATA, 0);
                    }
                    return keep(stage, got, true);
                }
                let want = usize::from(setup.length);
                let mut off = 0usize;
                while let Some((a, t)) = self.fetch(cx, ep) {
                    let len = t.length() as usize;
                    let moved = if setup.is_in() {
                        let mut b = vec![0u8; len];
                        cx.read(BusAddr(t.addr()), &mut b);
                        let n = len.min(want.saturating_sub(got.len()));
                        got.extend_from_slice(&b[..n]);
                        len
                    } else {
                        let n = len.min(out.len().saturating_sub(off));
                        cx.write(BusAddr(t.addr()), &out[off..off + n]);
                        off += n;
                        n
                    };
                    Self::retire(cx, a, &t, (len - moved) as u32, 0);
                    self.eps[usize::from(ep)].trb = a + TRB_SIZE as u64;
                    if !t.ctrl.is_set(TrbCtrl::CHN) {
                        break;
                    }
                }
                let e = &mut self.eps[usize::from(ep)];
                e.started = false;
                e.armed = false;
                self.ep_event(cx, ep, EpEvent::XferComplete, 0, 0);
                keep(Stage::Status, got, false)
            }
            Stage::Status => {
                let ep = u8::from(!(setup.length != 0 && setup.is_in()));
                let ok = self.ready(ep)
                    && matches!(
                        self.fetch(cx, ep).and_then(|(_, t)| t.kind()),
                        Some(TrbType::ControlStatus2 | TrbType::ControlStatus3)
                    );
                if !ok {
                    if !nrdy {
                        self.ep_event(
                            cx,
                            ep,
                            EpEvent::XferNotReady,
                            DEPEVT_STATUS_CONTROL_STATUS,
                            0,
                        );
                    }
                    return keep(stage, got, true);
                }
                let (a, t) = self.fetch(cx, ep).expect("checked");
                Self::retire(cx, a, &t, 0, 0);
                let e = &mut self.eps[usize::from(ep)];
                e.started = false;
                e.armed = false;
                self.ep_event(cx, ep, EpEvent::XferComplete, 0, 0);
                self.results.push_back(HostResult::Control(Some(got)));
                None
            }
        }
    }

    /// The rest of a chain after a short packet: skipped, `HWO` left set.
    /// Returns whether a TRB in it asked for an interrupt.
    fn skip_chain(&mut self, bus: &Bus, ep: u8, mut chained: bool) -> bool {
        let mut ioc = false;
        let i = usize::from(ep);
        while chained {
            let Some((a, t)) = self.fetch(bus, ep) else {
                break;
            };
            ioc |= t.ctrl.is_set(TrbCtrl::IOC);
            chained = t.ctrl.is_set(TrbCtrl::CHN);
            self.eps[i].trb = a + TRB_SIZE as u64;
        }
        ioc
    }

    /// The host's OUT transfer: packets of `mps` bytes poured into the TRB
    /// chain; a short packet (or a zero-length one) ends the transfer,
    /// completing the TRB it lands in and skipping the rest of the chain.
    fn step_out(
        &mut self,
        cx: &mut Ctx,
        ep: u8,
        data: Vec<u8>,
        mut sent: usize,
        zlp: bool,
    ) -> Option<HostOp> {
        let i = usize::from(ep);
        let mps = usize::from(self.eps[i].mps.max(1));
        let short_end = !data.len().is_multiple_of(mps);
        let zlp_needed = data.is_empty() || (data.len().is_multiple_of(mps) && zlp);
        loop {
            if self.eps[i].stalled {
                self.results.push_back(HostResult::BulkOut { ep, sent });
                return None;
            }
            let left = data.len() - sent;
            if left == 0 && !zlp_needed {
                self.results.push_back(HostResult::BulkOut { ep, sent });
                return None;
            }
            if !self.ready(ep) {
                return Some(HostOp::BulkOut {
                    ep,
                    data,
                    sent,
                    zlp,
                });
            }
            let Some((a, t)) = self.fetch(cx, ep) else {
                self.eps[i].armed = false;
                return Some(HostOp::BulkOut {
                    ep,
                    data,
                    sent,
                    zlp,
                });
            };
            let cap = t.length() as usize;
            let done = self.eps[i].partial as usize;
            if left == 0 {
                // The zero-length packet ends the transfer in this TRB.
                self.end_short(cx, ep, a, &t, cap - done.min(cap));
                self.results.push_back(HostResult::BulkOut { ep, sent });
                return None;
            }
            let n = left.min(cap.saturating_sub(done));
            cx.write(BusAddr(t.addr() + done as u64), &data[sent..sent + n]);
            sent += n;
            let filled = done + n;
            if filled < cap {
                // All the data is in (n == left).
                if short_end {
                    self.end_short(cx, ep, a, &t, cap - filled);
                    self.results.push_back(HostResult::BulkOut { ep, sent });
                    return None;
                }
                self.eps[i].partial = filled as u32;
                continue;
            }
            self.eps[i].partial = 0;
            if sent == data.len() && short_end {
                // The short packet filled the TRB exactly.
                self.end_short(cx, ep, a, &t, 0);
                self.results.push_back(HostResult::BulkOut { ep, sent });
                return None;
            }
            Self::retire(cx, a, &t, 0, 0);
            self.eps[i].trb = a + TRB_SIZE as u64;
            if t.ctrl.is_set(TrbCtrl::IOC) {
                self.ep_event(cx, ep, EpEvent::XferInProgress, DEPEVT_STATUS_IOC, 0);
            }
        }
    }

    /// A short packet completed the TRB at `a` with `remaining` bytes
    /// unused: retire it, skip the rest of its chain, and raise the event
    /// if anything in it asked for one.
    fn end_short(&mut self, cx: &mut Ctx, ep: u8, a: u64, t: &Trb, remaining: usize) {
        let i = usize::from(ep);
        Self::retire(cx, a, t, remaining as u32, 0);
        self.eps[i].partial = 0;
        self.eps[i].trb = a + TRB_SIZE as u64;
        let mut ioc = t.ctrl.is_set(TrbCtrl::IOC) || t.ctrl.is_set(TrbCtrl::ISP_IMI);
        ioc |= self.skip_chain(cx, ep, t.ctrl.is_set(TrbCtrl::CHN));
        if ioc {
            self.ep_event(
                cx,
                ep,
                EpEvent::XferInProgress,
                DEPEVT_STATUS_SHORT | DEPEVT_STATUS_IOC,
                0,
            );
        }
    }

    fn step_in(&mut self, cx: &mut Ctx, ep: u8, mut got: Vec<u8>) -> Option<HostOp> {
        let i = usize::from(ep);
        loop {
            if self.eps[i].stalled {
                self.results.push_back(HostResult::BulkIn { ep, data: got });
                return None;
            }
            if !self.ready(ep) {
                return Some(HostOp::BulkIn { ep, got });
            }
            let Some((a, t)) = self.fetch(cx, ep) else {
                self.eps[i].armed = false;
                return Some(HostOp::BulkIn { ep, got });
            };
            let len = t.length() as usize;
            let mut b = vec![0u8; len];
            cx.read(BusAddr(t.addr()), &mut b);
            got.extend_from_slice(&b);
            Self::retire(cx, a, &t, 0, 0);
            self.eps[i].trb = a + TRB_SIZE as u64;
            if t.ctrl.is_set(TrbCtrl::IOC) {
                self.ep_event(cx, ep, EpEvent::XferInProgress, DEPEVT_STATUS_IOC, 0);
            }
            if !t.ctrl.is_set(TrbCtrl::CHN) {
                self.results.push_back(HostResult::BulkIn { ep, data: got });
                return None;
            }
        }
    }

    // ---- registers -------------------------------------------------------

    fn read32(&mut self, offset: usize) -> u32 {
        if let Some((ep, sub)) = depcmd_ep(offset) {
            let e = &self.eps[usize::from(ep)];
            return match sub {
                0xc => {
                    let busy = e.stuck || e.busy_until.is_some();
                    e.reg | (u32::from(busy) << 10)
                }
                0x8 => e.params[0],
                0x4 => e.params[1],
                _ => e.params[2],
            };
        }
        match offset {
            o if o == GSNPSID.offset => self.cfg.snpsid,
            o if o == VER_NUMBER.offset => self.cfg.ver_number,
            o if o == VER_TYPE.offset => self.cfg.ver_type,
            o if (r::GHWPARAMS0.offset..=r::GHWPARAMS7.offset).contains(&o) => {
                self.cfg.hwparams[(o - r::GHWPARAMS0.offset) / 4]
            }
            o if o == r::GHWPARAMS8.offset => self.cfg.hwparams[8],
            o if o == r::GHWPARAMS9.offset => self.cfg.hwparams[9],
            o if o == GSTS.offset => {
                let host = Gctl(self.get(GCTL.offset)).get(Gctl::PRTCAPDIR) == r::GCTL_PRTCAP_HOST;
                u32::from(host)
            }
            o if o == GEVNTCOUNT.offset => {
                if self.has(Fault::CountOverflow) {
                    return (self.get(GEVNTSIZ.offset) & 0xffff) + 4;
                }
                self.ev_count | (u32::from(self.ev_ehb) << 31)
            }
            o if o == DSTS.offset => {
                (self.speed_code & 7)
                    | (u32::from(self.link.raw()) << 18)
                    | (u32::from(self.halted) << 22)
            }
            o if o == DGCMD.offset => self.get(o) & !(1 << 10),
            o => self.get(o),
        }
    }

    fn write32(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        let now = cx.now();
        if let Some((ep, sub)) = depcmd_ep(offset) {
            let i = usize::from(ep);
            match sub {
                0xc => {
                    let cmd = Depcmd(v);
                    let kind = cmd.get(Depcmd::CMD);
                    let no_response = kind == DEPCMD_UPDATETRANSFER && !cmd.is_set(Depcmd::CMDACT);
                    if cmd.is_set(Depcmd::CMDACT) || no_response {
                        self.command(cx, ep, cmd);
                        self.progress(cx);
                    }
                }
                0x8 => self.eps[i].params[0] = v,
                0x4 => self.eps[i].params[1] = v,
                _ => self.eps[i].params[2] = v,
            }
            return;
        }
        match offset {
            o if o == DCTL.offset => {
                let d = Dctl(v);
                let mut stored = v;
                if d.is_set(Dctl::CSFTRST) {
                    self.stats.soft_resets += 1;
                    self.device_reset();
                    self.reset_until = Some(now + self.cfg.soft_reset_latency);
                    stored = 0x00f0_0000 | (1 << 30);
                } else if self.reset_until.is_some() {
                    stored |= 1 << 30;
                }
                let req = d.get(Dctl::ULSTCHNGREQ);
                if req != 0 {
                    self.link = LinkState::from_raw(req as u8);
                }
                let run = d.is_set(Dctl::RUN_STOP) && !d.is_set(Dctl::CSFTRST);
                if run != self.running {
                    self.running = run;
                    self.halt_at = Some(now + self.cfg.run_stop_latency);
                    if !run {
                        self.connected = false;
                        self.connect_at = None;
                        self.ops.clear();
                    }
                }
                self.set(DCTL.offset, stored);
            }
            o if o == GEVNTADRLO.offset || o == GEVNTADRHI.offset => {
                self.set(o, v);
                self.ev_wpos = 0;
                self.ev_count = 0;
            }
            o if o == GEVNTCOUNT.offset => {
                self.ev_count = self.ev_count.saturating_sub(v & 0xfffc);
                if v & (1 << 31) != 0 {
                    self.ev_ehb = false;
                }
            }
            o if o == DGCMD.offset => {
                if v & (1 << 10) != 0 {
                    self.stats.generic_commands += 1;
                    self.generic.push((v & 0xff, self.get(r::DGCMDPAR.offset)));
                }
                self.set(o, v & !(1 << 10));
            }
            o if o == GCTL.offset => self.set(o, v),
            o => self.set(o, v),
        }
    }
}

impl Device for Dwc3Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        if offset <= r::XHCI_REGS_END {
            return self.xhci.mmio_read(cx, offset, width);
        }
        sim::catch_up(self, cx);
        let base = offset & !3;
        let lo = u64::from(self.read32(base));
        let hi = if width == Width::W64 {
            u64::from(self.read32(base + 4))
        } else {
            0
        };
        ((lo | (hi << 32)) >> ((offset & 3) * 8)) & width.mask()
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        if offset <= r::XHCI_REGS_END {
            self.xhci.mmio_write(cx, offset, width, value);
            return;
        }
        sim::catch_up(self, cx);
        match width {
            Width::W64 => {
                self.write32(cx, offset, value as u32);
                self.write32(cx, offset + 4, (value >> 32) as u32);
            }
            Width::W32 => self.write32(cx, offset, value as u32),
            Width::W16 | Width::W8 => {
                let base = offset & !3;
                let shift = (offset & 3) * 8;
                let mask = (width.mask() as u32) << shift;
                let cur = self.read32(base);
                self.write32(cx, base, (cur & !mask) | (((value as u32) << shift) & mask));
            }
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let a = self.timers(cx);
        self.progress(cx);
        let b = self.xhci.tick(cx);
        match (a, b) {
            (Some(x), Some(y)) => Some(x.min(y)),
            (x, y) => x.or(y),
        }
    }

    fn irq_asserted(&self) -> bool {
        let siz = self.get(GEVNTSIZ.offset);
        (self.ev_count > 0 && siz & (1 << 31) == 0) || self.xhci.irq_asserted()
    }
}

/// Configuration space of the PCI function: `8086:device_id`, class
/// `0x0c03fe` (USB device).
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    ConfigBytes::new()
        .with_id(PciId::new(vendor::INTEL, cfg.device_id))
        .with_class(0x0c_03fe)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identifies_and_resets() {
        let mut m = Dwc3Model::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0x1000_0000));
        assert_eq!(
            m.mmio_read(&mut cx, GSNPSID.offset, Width::W32),
            0x5533_330a
        );
        m.mmio_write(&mut cx, DCTL.offset, Width::W32, 1 << 30);
        assert_ne!(m.mmio_read(&mut cx, DCTL.offset, Width::W32) & (1 << 30), 0);
        let t = cx.now() + Duration::from_micros(10);
        m.tick(cx.at(t));
        assert_eq!(m.mmio_read(&mut cx, DCTL.offset, Width::W32) & (1 << 30), 0);
        assert_eq!(m.stats.soft_resets, 1);
    }
}
