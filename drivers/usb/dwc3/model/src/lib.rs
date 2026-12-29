//! # halos-dwc3-model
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
//! * isochronous endpoints serviced by (micro)frame number: XferNotReady
//!   with the frame (once per transfer, again after End Transfer), Start
//!   Transfer refused with Bus Expiry unless its frame is in the next two
//!   seconds, one `ISOCHRONOUS_FIRST` chain per service interval with the
//!   frame written back into `SID_SOFN`, missed intervals
//!   ([`Fault::MissIsoc`]), and the DWC_usb31 1.70a frame-number erratum
//!   ([`ModelConfig::isoc_frame_bits`]);
//! * bulk streams: stream-capable Start Transfer with the stream id, the
//!   host taking it (StreamEvt Found) or rejecting it (NoStream), the host
//!   priming later ([`ModelConfig::host_primes_streams`]) or not, `DGCMD`
//!   Set Endpoint Prime, `LST` ending a stream's transfer with
//!   XferComplete, the NoStream an End Transfer causes;
//! * sequences the databook forbids are refused and recorded in
//!   [`Dwc3Model::violations`] (an isochronous Start Transfer with no
//!   XferNotReady, a service interval not starting with
//!   `ISOCHRONOUS_FIRST`, a stream id not matching the TRBs, a TX FIFO
//!   outside the RAM);
//! * the xHCI register window (`0x0..0x8000`) is a [`xhci_model::XhciModel`]
//!   for host role;
//! * faults ([`Fault`]) and surprise removal ([`Dwc3Model::vanish`]).
//!
//! It decodes with the driver's `regs` and `wire` but its behaviour is
//! written here, from the databook's side.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

#[cfg(feature = "stack")]
pub mod fixture;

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
use dwc3::wire::cmd::{depcfg, dgcmd};
use dwc3::wire::event::{
    DEPEVT_STATUS_CONTROL_DATA, DEPEVT_STATUS_CONTROL_STATUS, DEPEVT_STATUS_IOC, DEPEVT_STATUS_LST,
    DEPEVT_STATUS_MISSED_ISOC, DEPEVT_STATUS_SHORT, DEPEVT_STREAM_NOSTREAM, DEPEVT_STREAM_PRIME,
    DEPEVT_STREAMEVT_FOUND, DEPEVT_STREAMEVT_NOTFOUND, DepEvt, DevEvent, DevEvt, EpEvent, Event,
    LinkState,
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
    /// STAR 9001202023 (DWC_usb31 1.70a and earlier): bits 15:14 of the
    /// frame number in a high/full-speed isochronous IN XferNotReady are
    /// off by this many (`None`: reported right).
    pub isoc_frame_bits: Option<u8>,
    /// A host that primes a stream endpoint when it gets a buffer for a
    /// stream it rejected (the USB 3 rule); `false` is the host that
    /// leaves the endpoint idle, which the driver works around.
    pub host_primes_streams: bool,
    /// `DEVTEN` bits the core implements. The others read as zero.
    pub devten: u32,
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
            isoc_frame_bits: None,
            host_primes_streams: true,
            devten: 0x1fff,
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
    /// The next control data or status TRB is preempted by another
    /// SETUP. Queue that next transfer with [`Dwc3Model::control`].
    /// An End Transfer on a regular endpoint before the next SETUP
    /// is armed wedges CMDACT, as on affected hardware.
    SetupPending,
    /// Hold the link-state handoff busy via DSTS.DCNRD.
    ControllerNotReady,
    /// Report an error status for the next device generic command.
    GenericStatus(u8),
    /// `GEVNTCOUNT` reads beyond the buffer.
    CountOverflow,
    /// The next isochronous service interval on this physical endpoint is
    /// missed: its TRB is written back `MISSED_ISOC`.
    MissIsoc(u8),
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
    /// An isochronous transfer: one entry per service interval, the
    /// (micro)frame it was serviced in and the payload (IN: what the
    /// device sent; OUT: what the device took), `None` when the device had
    /// no TRB ready or the interval was missed.
    Isoc {
        /// Physical endpoint.
        ep: u8,
        /// `(frame, payload)` per interval.
        intervals: Vec<(u16, Option<Vec<u8>>)>,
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
        stream: Option<u16>,
    },
    BulkIn {
        ep: u8,
        got: Vec<u8>,
        stream: Option<u16>,
    },
    Isoc {
        ep: u8,
        left: u32,
        out: VecDeque<Vec<u8>>,
        got: Vec<(u16, Option<Vec<u8>>)>,
    },
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Ep {
    configured: bool,
    kind: u8,
    mps: u16,
    nrdy_en: bool,
    /// Service interval in (micro)frames (isochronous).
    interval: u32,
    /// `DEPCFG` stream capable.
    stream_capable: bool,
    /// The stream id the transfer was started with.
    stream: u16,
    /// The host took the stream (Found or primed).
    stream_active: bool,
    /// Isochronous: XferNotReady reported since the last End Transfer.
    nrdy_sent: bool,
    /// Isochronous: the absolute (micro)frame of the next service.
    next_service: u64,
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
    setup_blocked: bool,
    connect_at: Option<Instant>,
    speed_code: u32,
    link: LinkState,
    ops: VecDeque<HostOp>,
    results: VecDeque<HostResult>,
    next_resource: u8,
    bus: Presence,
    violations: Vec<String>,
    wake: Option<Instant>,
    now: Instant,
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
            setup_blocked: false,
            connect_at: None,
            speed_code: r::SPEED_SUPER,
            link: LinkState::SsDisabled,
            ops: VecDeque::new(),
            results: VecDeque::new(),
            next_resource: 1,
            bus: Presence::new(r::REGS_SIZE),
            violations: Vec::new(),
            wake: None,
            now: Instant::from_nanos(0),
            cfg,
        };
        m.set(GCTL.offset, 0x0000_3000);
        m.set(r::GUSB2PHYCFG.offset, 0x0000_2540);
        m.set(r::GUSB3PIPECTL.offset, 0x0102_0002);
        m.set(r::GRXTHRCFG.offset, 0);
        // TX FIFOs as synthesised: ep0 IN 0x42 words at 0, then 0x84 each.
        m.set(r::GTXFIFOSIZ.offset, 0x42);
        for n in 1..8usize {
            let start = 0x42 + (n as u32 - 1) * 0x84;
            m.set(r::GTXFIFOSIZ.offset + n * 4, (start << 16) | 0x84);
        }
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
    /// Sequences the model refused (empty when the driver kept to the
    /// databook).
    #[must_use]
    pub fn violations(&self) -> &[String] {
        &self.violations
    }
    fn violation(&mut self, what: String) {
        self.violations.push(what);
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
        self.setup_blocked = false;
        self.ops.clear();
        if self.connected {
            self.connected = false;
            self.link = LinkState::RxDetect;
            self.device_event(cx, DevEvent::Disconnect, 0);
        }
    }

    /// A bus reset from the host (and Connect Done again).
    pub fn bus_reset(&mut self, cx: &mut Ctx) {
        self.setup_blocked = false;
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
            stream: None,
        });
    }

    /// The host sends `data` to stream `stream` of OUT physical endpoint
    /// `ep` once the device starts that stream.
    pub fn bulk_out_stream(&mut self, ep: u8, stream: u16, data: &[u8]) {
        self.ops.push_back(HostOp::BulkOut {
            ep,
            data: data.to_vec(),
            sent: 0,
            zlp: false,
            stream: Some(stream),
        });
    }

    /// The host reads stream `stream` of IN physical endpoint `ep` once
    /// the device starts it (the transfer ends with the `LST` TRB).
    pub fn bulk_in_stream(&mut self, ep: u8, stream: u16) {
        self.ops.push_back(HostOp::BulkIn {
            ep,
            got: Vec::new(),
            stream: Some(stream),
        });
    }

    /// The host polls isochronous IN physical endpoint `ep` for
    /// `intervals` service intervals.
    pub fn isoc_in(&mut self, ep: u8, intervals: u32) {
        self.ops.push_back(HostOp::Isoc {
            ep,
            left: intervals,
            out: VecDeque::new(),
            got: Vec::new(),
        });
    }

    /// The host sends one packet per service interval to isochronous OUT
    /// physical endpoint `ep`.
    pub fn isoc_out(&mut self, ep: u8, packets: &[Vec<u8>]) {
        self.ops.push_back(HostOp::Isoc {
            ep,
            left: packets.len() as u32,
            out: packets.iter().cloned().collect(),
            got: Vec::new(),
        });
    }

    /// Bytes collected so far by the first queued bulk IN read of `ep`.
    /// A continuously chained external ring can have no final TRB to
    /// complete the host request. Observing its bytes leaves it pending.
    pub fn pending_bulk_in(&self, ep: u8) -> Option<&[u8]> {
        self.ops.iter().find_map(|op| match op {
            HostOp::BulkIn {
                ep: number, got, ..
            } if *number == ep => Some(got.as_slice()),
            _ => None,
        })
    }

    /// The host reads one transfer from IN physical endpoint `ep`.
    pub fn bulk_in(&mut self, ep: u8) {
        self.ops.push_back(HostOp::BulkIn {
            ep,
            got: Vec::new(),
            stream: None,
        });
    }

    // ---- events ----------------------------------------------------------

    fn push_event(&mut self, bus: &mut Bus, ev: Event) {
        if !self.bus.is_present() {
            return;
        }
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
        if let Some(pos) = self
            .faults
            .iter()
            .position(|f| matches!(f, Fault::CommandStatus(e, _) if *e == ep))
            && let Fault::CommandStatus(_, s) = self.faults.remove(pos)
        {
            status = u32::from(s);
        }
        if ep > 1 && kind == DEPCMD_ENDTRANSFER && self.setup_blocked {
            self.violation(format!("ep{ep}: End Transfer with incoming SETUP blocked"));
            self.eps[i].stuck = true;
        }
        let mut param_out = cmd.get(Depcmd::PARAM);
        match kind {
            _ if status != 0 || self.eps[i].stuck || self.has(Fault::StuckCommand(ep)) => {}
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
                e.nrdy_en = params[1] & depcfg::XFER_NOT_READY_EN != 0;
                e.stream_capable = params[1] & depcfg::STREAM_CAPABLE != 0;
                e.interval = 1 << ((params[1] >> depcfg::BINTERVAL_M1_SHIFT) & 0xff).min(15);
            }
            DEPCMD_SETTRANSFRESOURCE | DEPCMD_GETEPSTATE => {}
            DEPCMD_STARTTRANSFER => {
                let p = cmd.get(Depcmd::PARAM);
                let isoc = ep > 1 && self.eps[i].kind == 1;
                let mut expired = false;
                if self.eps[i].started {
                    status = 1; // No Resource: a transfer is active.
                } else if isoc {
                    if !self.eps[i].nrdy_sent {
                        self.violation(format!(
                            "ep{ep}: isochronous Start Transfer with no XferNotReady since the last End Transfer"
                        ));
                    }
                    // The frame must be ahead, within the 16-bit
                    // counter's next half (two seconds of microframes).
                    let now = self.frame_at(cx.now());
                    let delta = u64::from(p.wrapping_sub(now as u32) & 0xffff);
                    if delta == 0 || delta >= 0x8000 {
                        status = 2; // Bus Expiry
                        expired = true;
                        param_out = 0;
                    } else {
                        self.eps[i].next_service = now + delta;
                    }
                }
                if status == 0 && !expired {
                    let e = &mut self.eps[i];
                    e.started = true;
                    e.armed = true;
                    e.trb = (u64::from(params[0]) << 32) | u64::from(params[1]);
                    e.partial = 0;
                    e.resource = self.next_resource & 0x7f;
                    self.next_resource = self.next_resource.wrapping_add(1).max(1);
                    param_out = u32::from(self.eps[i].resource);
                    if ep == 0
                        && self.setup_blocked
                        && self.fetch(cx, 0).and_then(|(_, t)| t.kind())
                            == Some(TrbType::ControlSetup)
                    {
                        self.setup_blocked = false;
                    }
                    if ep > 1 && self.eps[i].stream_capable {
                        self.start_stream(cx, ep, p as u16);
                    }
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
                e.nrdy_sent = false;
                e.stream_active = false;
                if cmd.is_set(Depcmd::CMDIOC) {
                    self.ep_event(
                        cx,
                        ep,
                        EpEvent::CmdComplete,
                        0,
                        (DEPCMD_ENDTRANSFER << 8) as u16,
                    );
                    // "The END_TRANSFER command will cause the controller
                    // to generate a NoStream Event".
                    if ep > 1 && self.eps[i].stream_capable {
                        self.ep_event(
                            cx,
                            ep,
                            EpEvent::Stream,
                            DEPEVT_STREAMEVT_NOTFOUND,
                            DEPEVT_STREAM_NOSTREAM,
                        );
                    }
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
        if kind == DEPCMD_STARTTRANSFER
            && cmd.is_set(Depcmd::CMDIOC)
            && !self.faults.contains(&Fault::StuckCommand(ep))
        {
            self.ep_event(
                cx,
                ep,
                EpEvent::CmdComplete,
                status as u8,
                (DEPCMD_STARTTRANSFER << 8) as u16,
            );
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
                stream,
            } => {
                if !self.stream_ready(cx, ep, stream) {
                    return Some(HostOp::BulkOut {
                        ep,
                        data,
                        sent,
                        zlp,
                        stream,
                    });
                }
                self.step_out(cx, ep, data, sent, zlp, stream)
            }
            HostOp::BulkIn { ep, got, stream } => {
                if !self.stream_ready(cx, ep, stream) {
                    return Some(HostOp::BulkIn { ep, got, stream });
                }
                self.step_in(cx, ep, got, stream)
            }
            HostOp::Isoc { ep, left, out, got } => self.step_isoc(cx, ep, left, out, got),
        }
    }

    fn ready(&self, ep: u8) -> bool {
        let e = &self.eps[usize::from(ep)];
        e.started && e.armed && e.busy_until.is_none() && !e.stuck
    }

    #[allow(clippy::too_many_lines)]
    fn preempted(&mut self, cx: &mut Ctx, ep: u8, data: bool) -> bool {
        let Some(i) = self.faults.iter().position(|f| *f == Fault::SetupPending) else {
            return false;
        };
        let Some((addr, trb)) = self.fetch(cx, ep) else {
            return false;
        };
        self.faults.remove(i);
        self.setup_blocked = true;
        Self::retire(cx, addr, &trb, trb.length(), 2);
        let target = &mut self.eps[usize::from(ep)];
        target.started = false;
        target.armed = false;
        self.ep_event(cx, ep, EpEvent::XferComplete, 0, 0);
        if data {
            self.ep_event(
                cx,
                ep ^ 1,
                EpEvent::XferNotReady,
                DEPEVT_STATUS_CONTROL_STATUS,
                0,
            );
        }
        self.results.push_back(HostResult::Control(None));
        true
    }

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
                if self.preempted(cx, ep, true) {
                    return None;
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
                if self.preempted(cx, ep, false) {
                    return None;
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
    /// Returns whether a TRB in it asked for an interrupt, and whether one
    /// was the last of a stream's transfer (`LST`).
    fn skip_chain(&mut self, bus: &Bus, ep: u8, mut chained: bool) -> (bool, bool) {
        let mut ioc = false;
        let mut lst = false;
        let i = usize::from(ep);
        while chained {
            let Some((a, t)) = self.fetch(bus, ep) else {
                break;
            };
            ioc |= t.ctrl.is_set(TrbCtrl::IOC);
            lst |= t.ctrl.is_set(TrbCtrl::LST);
            chained = t.ctrl.is_set(TrbCtrl::CHN);
            self.eps[i].trb = a + TRB_SIZE as u64;
        }
        (ioc, lst)
    }

    /// Is the host's transfer free to move on `ep`? Always for a plain
    /// transfer; for a stream, once the device has started that stream
    /// and the host has taken it (or primes it now, if it is a host that
    /// primes).
    fn stream_ready(&mut self, cx: &mut Ctx, ep: u8, stream: Option<u16>) -> bool {
        let Some(s) = stream else { return true };
        let i = usize::from(ep);
        let e = self.eps[i];
        if !e.started || e.stream != s || !e.stream_capable {
            return false;
        }
        if e.stream_active {
            return true;
        }
        if self.cfg.host_primes_streams {
            // The host has a buffer for the stream it rejected: it primes
            // the endpoint and the controller ERDYs the started stream.
            self.eps[i].stream_active = true;
            self.ep_event(cx, ep, EpEvent::Stream, 0, DEPEVT_STREAM_PRIME);
            return true;
        }
        false
    }

    /// Does the host have a transfer waiting for stream `s` of `ep`?
    fn host_wants_stream(&self, ep: u8, s: u16) -> bool {
        self.ops.iter().any(|op| {
            matches!(op, HostOp::BulkIn { ep: e, stream: Some(x), .. }
                | HostOp::BulkOut { ep: e, stream: Some(x), .. } if *e == ep && *x == s)
        })
    }

    /// Start Transfer on a stream-capable endpoint: the stream id must be
    /// what the first TRB carries; the host takes the stream (StreamEvt
    /// Found) if it has a transfer for it, else rejects it (NoStream).
    /// Stream 0 is the no-op transfer Linux starts and ends at enable.
    fn start_stream(&mut self, cx: &mut Ctx, ep: u8, s: u16) {
        let i = usize::from(ep);
        self.eps[i].stream = s;
        self.eps[i].stream_active = false;
        if s == 0 {
            return;
        }
        if s >= 0xfffe {
            self.violation(format!(
                "ep{ep}: Start Transfer with reserved stream id {s:#x}"
            ));
        }
        let at = self.eps[i].trb;
        if let Some((_, t)) = self.fetch(cx, ep) {
            let sid = t.ctrl.get(TrbCtrl::SID_SOFN) as u16;
            if sid != s {
                self.violation(format!(
                    "ep{ep}: Start Transfer for stream {s} at a TRB of stream {sid}"
                ));
            }
        }
        self.eps[i].trb = at;
        if self.host_wants_stream(ep, s) {
            self.eps[i].stream_active = true;
            self.ep_event(cx, ep, EpEvent::Stream, DEPEVT_STREAMEVT_FOUND, s);
        } else {
            self.ep_event(
                cx,
                ep,
                EpEvent::Stream,
                DEPEVT_STREAMEVT_NOTFOUND,
                DEPEVT_STREAM_NOSTREAM,
            );
        }
    }

    /// A TRB of stream `s` must carry its id.
    fn check_sid(&mut self, ep: u8, stream: Option<u16>, t: &Trb) {
        if let Some(s) = stream {
            let sid = t.ctrl.get(TrbCtrl::SID_SOFN) as u16;
            if sid != s {
                self.violation(format!(
                    "ep{ep}: stream {s} transfer met a TRB of stream {sid}"
                ));
            }
        }
    }

    /// The stream's transfer ended with its `LST` TRB: XferComplete, the
    /// transfer is over.
    fn stream_complete(&mut self, cx: &mut Ctx, ep: u8, status: u8) {
        let i = usize::from(ep);
        self.eps[i].started = false;
        self.eps[i].armed = false;
        self.eps[i].stream_active = false;
        self.ep_event(cx, ep, EpEvent::XferComplete, status | DEPEVT_STATUS_LST, 0);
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
        stream: Option<u16>,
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
                    stream,
                });
            }
            let Some((a, t)) = self.fetch(cx, ep) else {
                self.eps[i].armed = false;
                return Some(HostOp::BulkOut {
                    ep,
                    data,
                    sent,
                    zlp,
                    stream,
                });
            };
            self.check_sid(ep, stream, &t);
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
            if t.ctrl.is_set(TrbCtrl::LST) && !t.ctrl.is_set(TrbCtrl::CHN) {
                let ioc = if t.ctrl.is_set(TrbCtrl::IOC) {
                    DEPEVT_STATUS_IOC
                } else {
                    0
                };
                self.stream_complete(cx, ep, ioc);
                self.results.push_back(HostResult::BulkOut { ep, sent });
                return None;
            }
            if t.ctrl.is_set(TrbCtrl::IOC) {
                self.ep_event(cx, ep, EpEvent::XferInProgress, DEPEVT_STATUS_IOC, 0);
            }
        }
    }

    /// A short packet completed the TRB at `a` with `remaining` bytes
    /// unused: retire it, skip the rest of its chain, and raise the event
    /// if anything in it asked for one (XferComplete if the chain was the
    /// last of a stream's transfer).
    fn end_short(&mut self, cx: &mut Ctx, ep: u8, a: u64, t: &Trb, remaining: usize) {
        let i = usize::from(ep);
        Self::retire(cx, a, t, remaining as u32, 0);
        self.eps[i].partial = 0;
        self.eps[i].trb = a + TRB_SIZE as u64;
        let mut ioc = t.ctrl.is_set(TrbCtrl::IOC) || t.ctrl.is_set(TrbCtrl::ISP_IMI);
        let (chain_ioc, chain_lst) = self.skip_chain(cx, ep, t.ctrl.is_set(TrbCtrl::CHN));
        ioc |= chain_ioc;
        if t.ctrl.is_set(TrbCtrl::LST) || chain_lst {
            self.stream_complete(cx, ep, DEPEVT_STATUS_SHORT | DEPEVT_STATUS_IOC);
            return;
        }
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

    fn step_in(
        &mut self,
        cx: &mut Ctx,
        ep: u8,
        mut got: Vec<u8>,
        stream: Option<u16>,
    ) -> Option<HostOp> {
        let i = usize::from(ep);
        loop {
            if self.eps[i].stalled {
                self.results.push_back(HostResult::BulkIn { ep, data: got });
                return None;
            }
            if !self.ready(ep) {
                return Some(HostOp::BulkIn { ep, got, stream });
            }
            let Some((a, t)) = self.fetch(cx, ep) else {
                self.eps[i].armed = false;
                return Some(HostOp::BulkIn { ep, got, stream });
            };
            self.check_sid(ep, stream, &t);
            let len = t.length() as usize;
            let mut b = vec![0u8; len];
            cx.read(BusAddr(t.addr()), &mut b);
            got.extend_from_slice(&b);
            Self::retire(cx, a, &t, 0, 0);
            self.eps[i].trb = a + TRB_SIZE as u64;
            let last = !t.ctrl.is_set(TrbCtrl::CHN);
            if last && t.ctrl.is_set(TrbCtrl::LST) {
                let ioc = if t.ctrl.is_set(TrbCtrl::IOC) {
                    DEPEVT_STATUS_IOC
                } else {
                    0
                };
                self.stream_complete(cx, ep, ioc);
                self.results.push_back(HostResult::BulkIn { ep, data: got });
                return None;
            }
            if t.ctrl.is_set(TrbCtrl::IOC) {
                self.ep_event(cx, ep, EpEvent::XferInProgress, DEPEVT_STATUS_IOC, 0);
            }
            if last {
                self.results.push_back(HostResult::BulkIn { ep, data: got });
                return None;
            }
        }
    }

    // ---- isochronous -----------------------------------------------------

    /// Nanoseconds per (micro)frame at the connection speed.
    const fn frame_period(&self) -> u64 {
        if self.speed_code == r::SPEED_FULL {
            1_000_000
        } else {
            125_000
        }
    }
    /// The free-running (micro)frame counter.
    const fn frame_at(&self, now: Instant) -> u64 {
        now.as_nanos() / self.frame_period()
    }
    fn want_wake(&mut self, t: Instant) {
        self.wake = Some(self.wake.map_or(t, |w| w.min(t)));
    }

    /// The host's isochronous transfer: it asks every service interval.
    /// Before the endpoint is started the controller reports XferNotReady
    /// with the frame number (once until End Transfer); once started, each
    /// interval from the Start Transfer's frame on takes one
    /// `ISOCHRONOUS_FIRST` chain (if the driver has put one there and
    /// kicked), writes the frame into each TRB's `SID_SOFN` and raises
    /// XferInProgress for `IOC` (or a missed interval with `ISP_IMI`).
    #[allow(clippy::too_many_lines, clippy::many_single_char_names)]
    fn step_isoc(
        &mut self,
        cx: &mut Ctx,
        ep: u8,
        mut left: u32,
        mut out: VecDeque<Vec<u8>>,
        mut got: Vec<(u16, Option<Vec<u8>>)>,
    ) -> Option<HostOp> {
        let i = usize::from(ep);
        let is_in = ep & 1 == 1;
        loop {
            if left == 0 {
                self.results
                    .push_back(HostResult::Isoc { ep, intervals: got });
                return None;
            }
            let e = self.eps[i];
            let enabled = self.get(r::DALEPENA.offset) & (1 << ep) != 0;
            if !e.configured || e.kind != 1 || !enabled || e.stuck || e.busy_until.is_some() {
                return Some(HostOp::Isoc { ep, left, out, got });
            }
            let now = self.frame_at(cx.now());
            if !e.started {
                if !e.nrdy_sent && e.nrdy_en {
                    let mut p = (now & 0xffff) as u32;
                    let usb2 = matches!(self.speed_code, r::SPEED_HIGH | r::SPEED_FULL);
                    if let Some(k) = self.cfg.isoc_frame_bits
                        && usb2
                        && is_in
                    {
                        p = (p + (u32::from(k) << 14)) & 0xffff;
                    }
                    self.eps[i].nrdy_sent = true;
                    self.ep_event(cx, ep, EpEvent::XferNotReady, 0, p as u16);
                }
                return Some(HostOp::Isoc { ep, left, out, got });
            }
            if now < e.next_service {
                let at = Instant::from_nanos(e.next_service * self.frame_period());
                self.want_wake(at);
                return Some(HostOp::Isoc { ep, left, out, got });
            }
            let frame = e.next_service;
            self.eps[i].next_service = frame + u64::from(e.interval.max(1));
            let f16 = (frame & 0xffff) as u16;
            left -= 1;
            let packet = if is_in { None } else { out.pop_front() };
            let missed = self
                .faults
                .iter()
                .position(|f| *f == Fault::MissIsoc(ep))
                .map(|p| self.faults.remove(p))
                .is_some();
            let first = if e.armed { self.fetch(cx, ep) } else { None };
            let Some(mut cur) = first else {
                // Nothing ready for this interval: the host gets nothing.
                self.eps[i].armed = false;
                got.push((f16, None));
                continue;
            };
            if cur.1.kind() != Some(TrbType::IsochronousFirst) {
                self.violation(format!(
                    "ep{ep}: frame {f16:#x}: service interval starts with {:?}, not ISOCHRONOUS_FIRST",
                    cur.1.kind()
                ));
            }
            let mut data = Vec::new();
            let mut off = 0usize;
            let mut ioc = false;
            let mut imi = false;
            let mut node = 0;
            loop {
                let (a, t) = cur;
                if node > 0 && t.kind() != Some(TrbType::Isochronous) {
                    self.violation(format!(
                        "ep{ep}: frame {f16:#x}: chained TRB {:?}, not ISOCHRONOUS",
                        t.kind()
                    ));
                }
                let len = t.length() as usize;
                let moved = if missed {
                    0
                } else if is_in {
                    let mut b = vec![0u8; len];
                    cx.read(BusAddr(t.addr()), &mut b);
                    data.extend_from_slice(&b);
                    len
                } else {
                    let p = packet.as_deref().unwrap_or(&[]);
                    let n = len.min(p.len().saturating_sub(off));
                    cx.write(BusAddr(t.addr()), &p[off..off + n]);
                    off += n;
                    n
                };
                let size = ((len - moved) as u32 & 0x00ff_ffff)
                    | ((t.size.0 >> 24) & 3) << 24
                    | (u32::from(missed) << 28);
                cx.write_u32_le(BusAddr(a + 8), size);
                let ctrl = t
                    .ctrl
                    .without(TrbCtrl::HWO)
                    .with(TrbCtrl::SID_SOFN, u32::from(f16));
                cx.write_u32_le(BusAddr(a + 12), ctrl.0);
                self.eps[i].trb = a + TRB_SIZE as u64;
                ioc |= t.ctrl.is_set(TrbCtrl::IOC);
                imi |= t.ctrl.is_set(TrbCtrl::ISP_IMI);
                if !t.ctrl.is_set(TrbCtrl::CHN) {
                    break;
                }
                node += 1;
                let Some(next) = self.fetch(cx, ep) else {
                    self.violation(format!("ep{ep}: frame {f16:#x}: chain ends without a TRB"));
                    break;
                };
                cur = next;
            }
            let payload = if missed {
                None
            } else if is_in {
                Some(data)
            } else {
                Some(packet.unwrap_or_default()[..off].to_vec())
            };
            got.push((f16, payload));
            if ioc || (missed && imi) {
                let mut status = 0;
                if ioc {
                    status |= DEPEVT_STATUS_IOC;
                }
                if missed {
                    status |= DEPEVT_STATUS_MISSED_ISOC;
                }
                self.ep_event(cx, ep, EpEvent::XferInProgress, status, f16);
            }
        }
    }

    // ---- registers -------------------------------------------------------

    /// `DGCMD` Set Endpoint Prime: the controller ERDYs the stream the
    /// endpoint was started with; a host with a buffer for it takes it.
    fn prime(&mut self, cx: &mut Ctx, ep: u8) {
        let i = usize::from(ep);
        let e = self.eps[i];
        if ep > 1
            && e.started
            && e.stream_capable
            && !e.stream_active
            && self.host_wants_stream(ep, e.stream)
        {
            self.eps[i].stream_active = true;
            self.ep_event(cx, ep, EpEvent::Stream, DEPEVT_STREAMEVT_FOUND, e.stream);
        }
    }

    /// A TX FIFO must lie inside the TX RAM and, for an endpoint other than
    /// ep0, after ep0's FIFO.
    fn check_txfifo(&mut self, n: usize, v: u32) {
        if v == 0 || (n > 0 && v == 1 << 15) {
            return;
        }
        let dwc3 = self.cfg.snpsid >> 16 == 0x5533;
        let depth = v & if dwc3 { 0xffff } else { 0x7fff };
        let start = v >> 16;
        let hw = &self.cfg.hwparams;
        let ram = if hw[1] & (1 << 23) != 0 {
            hw[6] >> 16
        } else {
            hw[7] & 0xffff
        };
        let fifo0 = self.get(r::GTXFIFOSIZ.offset) & 0xffff;
        if start + depth > ram || (n > 0 && start < fifo0) {
            self.violation(format!(
                "TX FIFO {n}: {depth} words at {start} outside the {ram}-word RAM or over ep0's"
            ));
        }
    }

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
                let soffn = (self.frame_at(self.now) & 0x3fff) as u32;
                (self.speed_code & 7)
                    | (soffn << 3)
                    | (u32::from(self.link.raw()) << 18)
                    | (u32::from(self.halted) << 22)
                    | (u32::from(self.has(Fault::ControllerNotReady)) << 29)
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
                    let param = self.get(r::DGCMDPAR.offset);
                    self.generic.push((v & 0xff, param));
                    if v & 0xff == dgcmd::SET_ENDPOINT_PRIME {
                        self.prime(cx, (param & 0x1f) as u8);
                    }
                }
                let mut stored = v & !(1 << 10);
                if let Some(i) = self
                    .faults
                    .iter()
                    .position(|f| matches!(f, Fault::GenericStatus(_)))
                    && let Fault::GenericStatus(status) = self.faults.remove(i)
                {
                    stored |= u32::from(status & 0xf) << 12;
                }
                self.set(o, stored);
            }
            o if o == GCTL.offset => self.set(o, v),
            o if o == DEVTEN.offset => self.set(o, v & self.cfg.devten),
            o if (r::GTXFIFOSIZ.offset..r::GTXFIFOSIZ.offset + 32 * 4).contains(&o) => {
                self.check_txfifo((o - r::GTXFIFOSIZ.offset) / 4, v);
                self.set(o, v);
            }
            o => self.set(o, v),
        }
    }
}

impl Device for Dwc3Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        self.now = cx.now();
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
        self.now = cx.now();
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
        if !self.bus.is_present() {
            return None;
        }
        self.now = cx.now();
        let timers = self.timers(cx);
        self.wake = None;
        self.progress(cx);
        let a = match (timers, self.wake.take()) {
            (Some(x), Some(y)) => Some(x.min(y)),
            (x, y) => x.or(y),
        };
        let b = self.xhci.tick(cx);
        match (a, b) {
            (Some(x), Some(y)) => Some(x.min(y)),
            (x, y) => x.or(y),
        }
    }

    fn irq_asserted(&self) -> bool {
        let siz = self.get(GEVNTSIZ.offset);
        self.bus.is_present()
            && ((self.ev_count > 0 && siz & (1 << 31) == 0) || self.xhci.irq_asserted())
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
