//! A software USB4 host: the NHI's registers and hop-0 rings, and behind
//! them a tree of USB4 and Thunderbolt 3 routers answering the control
//! channel, for testing `halos-thunderbolt` under `halos-sim`.
//!
//! The NHI side follows `nhi_regs.h`: ring blocks, options, the notify and
//! interrupt-enable bit arrays (read-to-clear notify, as Intel's
//! auto-clear), the host router reset, the firmware mailbox. Only hop 0's
//! rings move frames: a TX doorbell makes the model read the posted
//! descriptors and frames from bus memory, mark them completed, and
//! answer each control packet into the posted RX buffers.
//!
//! The router side follows `tb_regs.h` and the USB4 specification as
//! Linux uses it: router configuration space (header, `ROUTER_CS_5/6`,
//! router operations through `ROUTER_CS_9/25/26` with the buffer
//! allocation and DP resource operations, sleep), adapters (lane adapters
//! with PHY, USB4 port and TMU capabilities, their state, width and lane
//! bonding, lock and hot-plug enable; PCIe and USB3 adapters with their
//! enables, LTSSM and bandwidth registers; DP IN and DP OUT adapters with
//! their enables, HopIDs, capabilities, the CM handshake and bandwidth
//! allocation mode), path tables, the time management unit (rate, time
//! sync, time disruption, the post-time handshake), Thunderbolt 3 link
//! controllers (port configured, reset, sleep and wake, lane bonding
//! attribute, DP sinks, the internal xHCI) and plug-events capability
//! (event enables, Titan Ridge PCIe bridge writes), and the control-channel
//! answers: reads, writes, the errors for an unreachable, locked or
//! missing adapter, plug events (sent only once the reporting router has
//! them enabled) and notifications.
//!
//! The model checks what the connection manager does, independently of
//! the driver: a DP stream only reaches its monitor (`DP_COMMON_CAP.DPRX_DONE`)
//! when the DP IN's resource is allocated, the capabilities were exchanged
//! after the CM handshake, both adapters are enabled, all three paths lead
//! from adapter to adapter through enabled hop entries (with NFC credits on
//! the video path's lane adapters) and the DP OUT's router runs its TMU;
//! lanes bond only when all four target widths are dual and the downstream
//! lane asks; a PCIe link to a Thunderbolt 3 router needs its link
//! controller told the port is configured. Sequences no correct CM
//! produces are recorded in [`ThunderboltModel::violations`].
//!
//! The model decodes packets with the driver's `wire` codecs but answers
//! from its own state. Device-level faults come from [`ModelConfig`] and
//! [`ThunderboltModel::inject`]; topology changes from
//! [`ThunderboltModel::plug`], [`ThunderboltModel::unplug`] and the monitor
//! and DPTX calls.

mod dp;
mod router;

use core::time::Duration;
use std::collections::VecDeque;

use hw::PciId;
use hw::time::{ms, us};
use sim::pci::ConfigBytes;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Instant, Presence, Width};

use thunderbolt::regs::{self, BAR0_SIZE, MAX_HOPS};
use thunderbolt::wire::config::{AdapterType, Hop};
use thunderbolt::wire::ctl::{
    self as wctl, CfgError, ErrorPkg, EventPkg, FRAME_SIZE, Header, PkgType,
};
use thunderbolt::wire::desc::{DESC_SIZE, Desc, RING_DESC_COMPLETED};
use thunderbolt::wire::route::Route;

pub use router::{CAP_TIME1, LC_CAP, ROUTER_CAP0, TMU_CAP};

/// Highest HopID every adapter supports.
pub const MAX_HOP_ID: u16 = 15;
/// Total buffers of every lane adapter (`ADP_CS_4.TOTAL_BUFFERS`).
pub const LANE_BUFFERS: u32 = 160;

/// What kind of router to put somewhere.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceSpec {
    /// Vendor id.
    pub vendor: u16,
    /// Device id.
    pub device: u16,
    /// USB4 major version (0: a Thunderbolt 3 router).
    pub usb4_version: u8,
    /// Has an internal xHCI (`ROUTER_CS_6.HCI`).
    pub xhci: bool,
    /// Both lanes of its upstream link train.
    pub dual_lane: bool,
    /// The router says its upstream link can be bonded (`PORT_CS_18.BE`,
    /// `TB_LC_PORT_ATTR.BE`) and its lane adapters support dual width.
    pub bondable: bool,
    /// Routers below its downstream USB4 port (adapter 3), at power on.
    pub below: Option<Box<DeviceSpec>>,
}

impl DeviceSpec {
    /// A USB4 dock: adapters 1-2 upstream USB4 port, 3-4 downstream USB4
    /// port, 5 PCIe up, 6 PCIe down, 7 USB3 up, 8 USB3 down, 9 DP OUT.
    /// Both lanes of its link come up; it does not offer bonding.
    #[must_use]
    pub fn dock() -> Self {
        Self {
            vendor: 0x8087,
            device: 0x0b26,
            usb4_version: 1,
            xhci: false,
            dual_lane: true,
            bondable: false,
            below: None,
        }
    }

    /// A Thunderbolt 3 device (a Titan Ridge): adapters 1-2 upstream lanes,
    /// 3-4 downstream lanes, 5 PCIe up, 6 PCIe down, 7 and 8 DP OUT; both
    /// lanes train and can be bonded; plug events, TIME2 and link
    /// controller capabilities.
    #[must_use]
    pub fn tbt3() -> Self {
        Self {
            vendor: 0x8086,
            device: thunderbolt::wire::lc::device::TITAN_RIDGE_4C_BRIDGE,
            usb4_version: 0,
            xhci: false,
            dual_lane: true,
            bondable: true,
            below: None,
        }
    }

    /// The same router offering to bond its link.
    #[must_use]
    pub fn bondable(self) -> Self {
        Self {
            dual_lane: true,
            bondable: true,
            ..self
        }
    }

    /// The same router with only the first lane of its link training.
    #[must_use]
    pub fn single_lane(self) -> Self {
        Self {
            dual_lane: false,
            bondable: false,
            ..self
        }
    }

    /// A dock with another dock behind it.
    #[must_use]
    pub fn chain(self, below: Self) -> Self {
        Self {
            below: Some(Box::new(below)),
            ..self
        }
    }

    fn is_usb4(&self) -> bool {
        self.usb4_version > 0
    }
}

/// A monitor on a DP OUT: the best link it trains (Mb/s per lane, lanes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Monitor {
    /// Link rate in Mb/s per lane (1620, 2700, 5400, 8100).
    pub rate: u32,
    /// Lanes (1, 2, 4).
    pub lanes: u32,
}

impl Monitor {
    /// An HBR2 x4 monitor (17.28 Gb/s tunnelled).
    pub const HBR2_X4: Self = Self {
        rate: 5400,
        lanes: 4,
    };
    /// An HBR3 x4 monitor (25.92 Gb/s tunnelled).
    pub const HBR3_X4: Self = Self {
        rate: 8100,
        lanes: 4,
    };
}

/// Model configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The NHI's PCI id.
    pub pci_id: PciId,
    /// `REG_CAPS` hop count.
    pub hop_count: u16,
    /// `REG_CAPS` version (`0x40` and up: the NHI can reset the host router).
    pub nhi_version: u8,
    /// The host router's USB4 version.
    pub host_usb4_version: u8,
    /// Firmware operation mode (`REG_OUTMAIL_CMD.OPMODE`).
    pub fw_mode: u8,
    /// Routers connected at power on, by host lane adapter (1 or 3).
    pub devices: Vec<(u8, DeviceSpec)>,
    /// Link training after a plug or a reset.
    pub train: Duration,
    /// How long `REG_RESET.HRR` stays set.
    pub reset_takes: Duration,
    /// The host router's DP IN adapters support bandwidth allocation mode
    /// (`DP_LOCAL_CAP.BW_MODE`).
    pub dp_bw_mode: bool,
    /// How long after a DP tunnel is complete the graphics driver finishes
    /// reading the DPRX capabilities.
    pub dprx_delay: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            pci_id: PciId::new(0x8086, 0x9a1b),
            hop_count: 12,
            nhi_version: 0x20,
            host_usb4_version: 1,
            fw_mode: 0,
            devices: vec![(1, DeviceSpec::dock())],
            train: ms(2),
            reset_takes: ms(10),
            dp_bw_mode: true,
            dprx_delay: Duration::ZERO,
        }
    }
}

/// The NHI function's configuration space: the id, the USB4 class, and
/// `VS_CAP_9.FW_READY` (the firmware answers at once).
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let c = ConfigBytes::new()
        .with_id(cfg.pci_id)
        .with_class(thunderbolt::quirks::PCI_CLASS_SERIAL_USB_USB4);
    c.set32(regs::vsec::VS_CAP_9, regs::vsec::VS_CAP_9_FW_READY);
    c.set32(regs::vsec::VS_CAP_16, 0x1003);
    c
}

/// Device-level faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Drop the next `n` answers (a lost packet; the driver retries).
    DropAnswers(u32),
    /// Corrupt the checksum of the next `n` answers.
    CorruptAnswers(u32),
    /// Routers report every router operation unsupported (`ONS`).
    RouterOpUnsupported,
    /// `ROUTER_CS_6.RR` never sets.
    NeverReady,
    /// Path entries never drain (`pending` stays set).
    HopsNeverDrain,
    /// Links never finish training.
    LinkNeverUp,
    /// Downstream adapters cannot be unlocked (every access below one is
    /// `TB_CFG_ERROR_LOCK`).
    StuckLock,
    /// The host router answers with a malformed header (reply bit clear).
    Malformed,
    /// The graphics driver never finishes reading the DPRX capabilities.
    DprxNeverDone,
    /// Every DP resource is taken by someone else (the allocation
    /// operation fails).
    DpResourceBusy,
}

/// Counters a test reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Stats {
    /// Control packets received.
    pub requests: u32,
    /// Plug/unplug acknowledgements received.
    pub plug_acks: u32,
    /// Notification acknowledgements received.
    pub notify_acks: u32,
    /// Events sent.
    pub events: u32,
    /// Answers dropped by a fault.
    pub dropped: u32,
    /// Downstream port resets seen.
    pub port_resets: u32,
    /// Host router resets seen.
    pub host_resets: u32,
    /// Titan Ridge PCIe bridge writes seen.
    pub pcie_bridge_writes: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Link {
    /// Nothing connected.
    Unplugged,
    /// Training until the given time.
    Training(Instant),
    /// Up.
    Up,
}

/// What a DP adapter knows beyond its registers.
#[derive(Debug, Clone, Default)]
struct DpState {
    /// DP OUT: the monitor on it.
    monitor: Option<Monitor>,
    /// DP OUT: the CM handshake completed since the last enable.
    handshake: bool,
    /// `DP_REMOTE_CAP` written since the last disable.
    remote_set: bool,
    /// DP IN: the router's DP resource is allocated to the CM.
    resource: bool,
    /// DP IN: when VE and AE were set.
    enabled_at: Option<Instant>,
    /// DP IN: the DPRX read is done.
    dprx_done: bool,
    /// DP IN: the allocation last acknowledged (Mb/s).
    allocated: Option<u32>,
}

#[derive(Debug, Clone)]
struct Adapter {
    kind: AdapterType,
    cfg: Vec<u32>,
    hops: Vec<[u32; 2]>,
    /// For a downstream lane adapter: the router attached, its link.
    child: Option<usize>,
    link: Link,
    /// Secondary lane of a dual link.
    secondary: bool,
    /// For a primary downstream lane: the link below is bonded.
    bonded: bool,
    dp: DpState,
}

#[derive(Debug, Clone)]
struct Router {
    spec: DeviceSpec,
    sw: Vec<u32>,
    ports: Vec<Adapter>,
    /// The adapter it is reached through (host: the NHI adapter).
    upstream: u8,
    /// Parent router and its adapter.
    parent: Option<(usize, u8)>,
    alive: bool,
    /// The post-time handshake completed (USB4 device routers).
    posted: bool,
    /// `ROUTER_CS_5.SLP` (USB4) or every link controller's `SLP` (TB3).
    asleep: bool,
}

/// NHI ring registers of one hop.
#[derive(Debug, Clone, Copy, Default)]
struct RingRegs {
    base: u64,
    size: u32,
    /// Host index (TX producer / RX consumer).
    host: u32,
    /// NHI index (TX consumer / RX producer).
    nhi: u32,
    flags: u32,
    extra: u32,
}

/// The model.
#[derive(Debug)]
pub struct ThunderboltModel {
    cfg: ModelConfig,
    presence: Presence,
    tx: [RingRegs; MAX_HOPS],
    rx: [RingRegs; MAX_HOPS],
    notify: [u32; 4],
    int_enable: [u32; 4],
    ivr: [u32; 8],
    throttle: [u32; 16],
    dma_misc: u32,
    reset_until: Option<Instant>,
    inmail_data: u32,
    inmail_cmd: u32,
    routers: Vec<Router>,
    outbox: VecDeque<(PkgType, Vec<u32>)>,
    faults: Vec<Fault>,
    drop: u32,
    corrupt: u32,
    stats: Stats,
    violations: Vec<String>,
    /// The time of the last access or tick.
    last_now: Instant,
}

impl ThunderboltModel {
    /// A host with `cfg.devices` connected and their links up.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            presence: Presence::new(BAR0_SIZE),
            tx: [RingRegs::default(); MAX_HOPS],
            rx: [RingRegs::default(); MAX_HOPS],
            notify: [0; 4],
            int_enable: [0; 4],
            ivr: [0; 8],
            throttle: [0; 16],
            dma_misc: 0,
            reset_until: None,
            inmail_data: 0,
            inmail_cmd: 0,
            routers: vec![router::host_router(&cfg)],
            outbox: VecDeque::new(),
            faults: Vec::new(),
            drop: 0,
            corrupt: 0,
            stats: Stats::default(),
            violations: Vec::new(),
            last_now: Instant::ZERO,
            cfg,
        };
        for (port, spec) in m.cfg.devices.clone() {
            m.attach(0, port, &spec, Link::Up);
        }
        m
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// Counters.
    #[must_use]
    pub const fn stats(&self) -> Stats {
        self.stats
    }

    /// Every sequence the model saw that a correct connection manager
    /// does not produce.
    #[must_use]
    pub fn violations(&self) -> &[String] {
        &self.violations
    }

    fn violation(&mut self, what: String) {
        self.violations.push(what);
    }

    /// Add a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::DropAnswers(n) => self.drop += n,
            Fault::CorruptAnswers(n) => self.corrupt += n,
            f => self.faults.push(f),
        }
    }

    /// Remove every standing fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
        self.drop = 0;
        self.corrupt = 0;
    }

    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }

    /// Surprise removal of the NHI: every read is all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    fn attach(&mut self, parent: usize, port: u8, spec: &DeviceSpec, link: Link) -> usize {
        let mut r = router::device_router(spec);
        r.parent = Some((parent, port));
        let id = self.routers.len();
        self.routers.push(r);
        // The upstream lane of the new router is up when its link is.
        let up = &mut self.routers[id].ports[1];
        up.link = link;
        let p = &mut self.routers[parent].ports[usize::from(port)];
        p.child = Some(id);
        p.link = link;
        p.bonded = false;
        if let Some(below) = spec.below.clone() {
            self.attach(id, 3, &below, link);
        }
        id
    }

    /// The router reached through `route`, as the host's control packets
    /// would reach it: `Err((code, port))` from the last router on the
    /// way if an adapter is unplugged, locked, or not a lane adapter.
    fn resolve(&self, route: Route) -> Result<usize, (CfgError, u8)> {
        let mut cur = 0usize;
        for d in 0..route.depth() {
            let p = route.port_at(d);
            let r = &self.routers[cur];
            let Some(a) = r.ports.get(usize::from(p)) else {
                return Err((CfgError::NoSuchPort, p));
            };
            if a.kind != AdapterType::Lane {
                return Err((CfgError::NoSuchPort, p));
            }
            let Some(child) = a.child.filter(|_| a.link == Link::Up) else {
                return Err((CfgError::PortNotConnected, p));
            };
            if a.cfg[4] & thunderbolt::wire::config::AdpCs4::LCK.mask() != 0
                || self.has(Fault::StuckLock)
            {
                return Err((CfgError::Lock, p));
            }
            cur = child;
        }
        Ok(cur)
    }

    /// The live router at `route` in the tree, whatever the state of the
    /// links and locks on the way (for the test-facing calls that act on
    /// devices, not through the control channel).
    fn locate(&self, route: Route) -> Option<usize> {
        let mut cur = 0usize;
        for d in 0..route.depth() {
            cur = self.routers[cur]
                .ports
                .get(usize::from(route.port_at(d)))?
                .child?;
        }
        self.routers[cur].alive.then_some(cur)
    }

    /// The configured route of router `id` (as its header says).
    fn route_of(&self, id: usize) -> Route {
        let w = &self.routers[id].sw;
        Route::new(u64::from(w[3] & 0x7fff_ffff) << 32 | u64::from(w[2])).unwrap_or(Route::ROOT)
    }

    /// Is router `id` configured (`ROUTER_CS_3.V`)?
    fn enumerated(&self, id: usize) -> bool {
        id == 0 || self.routers[id].sw[3] & (1 << 31) != 0
    }

    /// Plug `spec` into adapter `port` of the router at `route`: the link
    /// trains, then the router there reports the plug (if its hot plug is
    /// enabled). Returns false if there is no such free lane adapter.
    pub fn plug(&mut self, route: Route, port: u8, spec: &DeviceSpec, now: Instant) -> bool {
        let Ok(parent) = self.resolve(route) else {
            return false;
        };
        let free = self.routers[parent]
            .ports
            .get(usize::from(port))
            .is_some_and(|a| a.kind == AdapterType::Lane && !a.secondary && a.child.is_none());
        if !free {
            return false;
        }
        let until = now + self.cfg.train;
        self.attach(parent, port, spec, Link::Training(until));
        true
    }

    /// Pull whatever is plugged into adapter `port` of the router at
    /// `route`; the router reports the unplug.
    pub fn unplug(&mut self, route: Route, port: u8) -> bool {
        let Ok(parent) = self.resolve(route) else {
            return false;
        };
        let Some(child) = self.routers[parent]
            .ports
            .get(usize::from(port))
            .and_then(|a| a.child)
        else {
            return false;
        };
        self.kill(child);
        let a = &mut self.routers[parent].ports[usize::from(port)];
        a.child = None;
        a.link = Link::Unplugged;
        a.bonded = false;
        self.event(parent, port, true);
        true
    }

    fn kill(&mut self, id: usize) {
        self.routers[id].alive = false;
        for n in 0..self.routers[id].ports.len() {
            if let Some(c) = self.routers[id].ports[n].child.take() {
                self.kill(c);
            }
        }
        // Whatever streamed to a monitor below is gone.
        self.dp_lost();
    }

    /// Router `route` sends a notification with `error` for `port`.
    pub fn notify(&mut self, route: Route, port: u8, error: CfgError) {
        let e = ErrorPkg {
            header: Header::reply(route),
            error,
            port,
            pg: 0,
        };
        self.outbox.push_back((PkgType::Error, e.encode().to_vec()));
    }

    /// Send `n` spurious plug events for the host's adapter 3 (nothing
    /// is there: the CM finds nothing): fills the driver's event queue.
    pub fn flood_events(&mut self, n: u32) {
        for _ in 0..n {
            let ev = EventPkg {
                header: Header::reply(Route::ROOT),
                port: 3,
                unplug: false,
            };
            self.outbox
                .push_back((PkgType::Event, ev.encode().to_vec()));
            self.stats.events += 1;
        }
    }

    /// The path-table entry `hop` of adapter `port` of the router at
    /// `route` (for tests).
    #[must_use]
    pub fn hop(&self, route: Route, port: u8, hop: u16) -> Option<Hop> {
        let id = self.resolve(route).ok()?;
        let a = self.routers[id].ports.get(usize::from(port))?;
        a.hops.get(usize::from(hop)).map(|w| Hop::decode(*w))
    }

    /// Dword `offset` of adapter `port`'s configuration space at `route`.
    #[must_use]
    pub fn port_dword(&self, route: Route, port: u8, offset: u16) -> Option<u32> {
        let id = self.resolve(route).ok()?;
        self.routers[id]
            .ports
            .get(usize::from(port))?
            .cfg
            .get(usize::from(offset))
            .copied()
    }

    /// Dword `offset` of the router configuration space at `route`.
    #[must_use]
    pub fn router_dword(&self, route: Route, offset: u16) -> Option<u32> {
        let id = self.resolve(route).ok()?;
        self.routers[id].sw.get(usize::from(offset)).copied()
    }

    /// Is a link up at adapter `port` of the router at `route`?
    #[must_use]
    pub fn link_up(&self, route: Route, port: u8) -> bool {
        self.resolve(route)
            .ok()
            .and_then(|id| self.routers[id].ports.get(usize::from(port)))
            .is_some_and(|a| a.link == Link::Up)
    }

    /// Is the link below adapter `port` of the router at `route` bonded?
    #[must_use]
    pub fn bonded(&self, route: Route, port: u8) -> bool {
        self.resolve(route)
            .ok()
            .and_then(|id| self.routers[id].ports.get(usize::from(port)))
            .is_some_and(|a| a.bonded)
    }

    /// Is the router at `route` asleep?
    #[must_use]
    pub fn asleep(&self, route: Route) -> bool {
        self.resolve(route).is_ok_and(|id| self.routers[id].asleep)
    }
}

impl ThunderboltModel {
    // NHI rings
    // -----------------------------------------------------------------

    fn ring_on(r: &RingRegs) -> bool {
        r.flags & (1 << 31) != 0 && r.size >= 2 && r.base != 0
    }

    fn raise(&mut self, bit: u32) {
        self.notify[(bit / 32) as usize] |= 1 << (bit % 32);
    }

    /// Consume every descriptor the host posted on TX hop 0.
    fn run_tx(&mut self, cx: &mut Ctx) {
        let ring = self.tx[0];
        if !Self::ring_on(&ring) {
            return;
        }
        let mut cons = self.tx[0].nhi;
        while cons != ring.host % ring.size {
            let at = hw::BusAddr(ring.base + u64::from(cons) * DESC_SIZE as u64);
            let mut raw = [0u8; DESC_SIZE];
            cx.read(at, &mut raw);
            let d = Desc::decode(&raw);
            let len = d.bytes().min(FRAME_SIZE);
            let mut frame = vec![0u8; len];
            cx.read(hw::BusAddr(d.phys), &mut frame);
            let done = Desc {
                flags: d.flags | RING_DESC_COMPLETED,
                ..d
            };
            cx.write(at, &done.encode());
            cons = (cons + 1) % ring.size;
            self.tx[0].nhi = cons;
            self.raise(0);
            if let Ok(p) = wctl::decode(&frame, d.eof) {
                self.handle_packet(&p, cx.now());
            }
        }
    }

    /// Put queued packets into posted RX buffers on hop 0.
    fn run_rx(&mut self, cx: &mut Ctx) {
        let ring = self.rx[0];
        if !Self::ring_on(&ring) {
            return;
        }
        while let Some((kind, words)) = self.outbox.front().cloned() {
            let prod = self.rx[0].nhi;
            if prod == ring.host % ring.size {
                return; // no buffer posted
            }
            self.outbox.pop_front();
            let at = hw::BusAddr(ring.base + u64::from(prod) * DESC_SIZE as u64);
            let mut raw = [0u8; DESC_SIZE];
            cx.read(at, &mut raw);
            let d = Desc::decode(&raw);
            let mut bytes = [0u8; FRAME_SIZE];
            let Some(len) = wctl::encode(&words, &mut bytes) else {
                continue;
            };
            if self.corrupt > 0 && kind != PkgType::Event {
                self.corrupt -= 1;
                bytes[len - 1] ^= 0x55;
            }
            cx.write(hw::BusAddr(d.phys), &bytes[..len]);
            let done = Desc {
                phys: d.phys,
                length: len as u16,
                eof: kind as u8,
                sof: 0,
                flags: d.flags | RING_DESC_COMPLETED,
            };
            cx.write(at, &done.encode());
            self.rx[0].nhi = (prod + 1) % ring.size;
            self.raise(u32::from(self.cfg.hop_count));
        }
    }

    /// Links that finished training come up; their routers report it.
    fn train(&mut self, now: Instant) -> Option<Instant> {
        let never = self.has(Fault::LinkNeverUp);
        let mut next: Option<Instant> = None;
        let mut events = Vec::new();
        for id in 0..self.routers.len() {
            if !self.routers[id].alive {
                continue;
            }
            for n in 0..self.routers[id].ports.len() {
                if let Link::Training(at) = self.routers[id].ports[n].link {
                    if at <= now && !never {
                        self.routers[id].ports[n].link = Link::Up;
                        if self.routers[id].ports[n].child.is_some() {
                            events.push((id, n as u8));
                        }
                    } else if !never {
                        next = Some(next.map_or(at, |x: Instant| x.min(at)));
                    }
                }
            }
        }
        for (id, n) in events {
            self.event(id, n, false);
        }
        next
    }

    fn host_reset(&mut self, now: Instant) {
        self.stats.host_resets += 1;
        let until = now + self.cfg.train;
        self.reset_router(0, until);
    }
}

impl DwordRegs for ThunderboltModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        let now = cx.now();
        match offset {
            0x0..0x10000 => {
                let (rings, base) = if offset < 0x8000 {
                    (&self.tx, 0)
                } else {
                    (&self.rx, 0x8000)
                };
                let hop = (offset - base) / 16;
                let Some(r) = rings.get(hop) else { return 0 };
                match (offset - base) % 16 {
                    0 => r.base as u32,
                    4 => (r.base >> 32) as u32,
                    8 => {
                        if base == 0 {
                            r.nhi | r.host << 16
                        } else {
                            r.host | r.nhi << 16
                        }
                    }
                    _ => r.size | r.extra << 16,
                }
            }
            0x19800..0x37800 => {
                let (rings, base) = if offset < 0x29800 {
                    (&self.tx, 0x19800)
                } else {
                    (&self.rx, 0x29800)
                };
                let hop = (offset - base) / 32;
                let Some(r) = rings.get(hop) else { return 0 };
                match (offset - base) % 32 {
                    0 => r.flags,
                    4 if base == 0x29800 => r.extra,
                    _ => 0,
                }
            }
            0x37800..0x37810 => {
                let i = (offset - 0x37800) / 4;
                // Read to clear (Intel auto-clear).
                core::mem::take(&mut self.notify[i])
            }
            0x38200..0x38210 => self.int_enable[(offset - 0x38200) / 4],
            0x38c00..0x38c40 => self.throttle[(offset - 0x38c00) / 4],
            0x38c40..0x38c60 => self.ivr[(offset - 0x38c40) / 4],
            0x39640 => u32::from(self.cfg.hop_count) | u32::from(self.cfg.nhi_version) << 16,
            0x39864 => self.dma_misc,
            0x39898 => u32::from(self.reset_until.is_some_and(|t| now < t)),
            0x39900 => self.inmail_data,
            0x39904 => self.inmail_cmd,
            0x3990c => u32::from(self.cfg.fw_mode) << 8,
            _ => 0,
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let now = cx.now();
        match offset {
            0x0..0x10000 => {
                let tx = offset < 0x8000;
                let base = if tx { 0 } else { 0x8000 };
                let hop = (offset - base) / 16;
                let rings = if tx { &mut self.tx } else { &mut self.rx };
                let Some(r) = rings.get_mut(hop) else { return };
                match (offset - base) % 16 {
                    0 => r.base = (r.base & !0xffff_ffff) | u64::from(value),
                    4 => r.base = (r.base & 0xffff_ffff) | u64::from(value) << 32,
                    8 => {
                        if tx {
                            r.host = value >> 16;
                        } else {
                            r.host = value & 0xffff;
                        }
                    }
                    _ => {
                        // (Re)programming the size starts the indices over.
                        r.size = value & 0xffff;
                        r.nhi = 0;
                        r.host = 0;
                        if !tx {
                            r.extra = value >> 16;
                        }
                    }
                }
                if hop == 0 {
                    self.run_tx(cx);
                    self.run_rx(cx);
                }
            }
            0x19800..0x37800 => {
                let tx = offset < 0x29800;
                let base = if tx { 0x19800 } else { 0x29800 };
                let hop = (offset - base) / 32;
                let rings = if tx { &mut self.tx } else { &mut self.rx };
                let Some(r) = rings.get_mut(hop) else { return };
                match (offset - base) % 32 {
                    0 => r.flags = value,
                    4 if !tx => r.extra = value,
                    _ => {}
                }
                if hop == 0 {
                    self.run_rx(cx);
                }
            }
            0x37808..0x37810 => self.notify[(offset - 0x37808) / 4] &= !value,
            0x38200..0x38208 => self.int_enable[(offset - 0x38200) / 4] = value,
            0x38208..0x38210 => self.int_enable[(offset - 0x38208) / 4] &= !value,
            0x38c00..0x38c40 => self.throttle[(offset - 0x38c00) / 4] = value,
            0x38c40..0x38c60 => self.ivr[(offset - 0x38c40) / 4] = value,
            0x39864 => self.dma_misc = value,
            0x39898 => {
                if value & 1 != 0 {
                    self.reset_until = Some(now + self.cfg.reset_takes);
                    self.host_reset(now);
                    cx.wake_at(now + self.cfg.reset_takes);
                }
            }
            0x39900 => self.inmail_data = value,
            0x39904 => {
                // The firmware completes every command at once.
                self.inmail_cmd = value & !(1 << 31);
            }
            _ => {}
        }
    }
}

impl Device for ThunderboltModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.last_now = cx.now();
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.last_now = cx.now();
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let now = cx.now();
        self.last_now = now;
        if self.reset_until.is_some_and(|t| now >= t) {
            self.reset_until = None;
        }
        let next = self.train(now);
        self.dp_update(now);
        let next = match (next, self.dp_next_wake().filter(|t| *t > now)) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        self.run_tx(cx);
        self.run_rx(cx);
        let next = match (next, self.reset_until) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        // Keep polling for posted buffers while answers wait.
        if self.outbox.is_empty() {
            next
        } else {
            Some(next.map_or(now + us(10), |n| n.min(now + us(10))))
        }
    }

    fn irq_asserted(&self) -> bool {
        self.notify
            .iter()
            .zip(self.int_enable.iter())
            .any(|(n, e)| n & e != 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use thunderbolt::wire::config::{AdpCs4, ROUTER_CS_25, ROUTER_CS_26};
    use thunderbolt::wire::usb4::RouterOp;

    #[test]
    fn registers_and_routing() {
        let mut m = ThunderboltModel::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0));
        assert_eq!(m.mmio_read(&mut cx, 0x39640, Width::W32), 0xc | 0x20 << 16);
        // The dock is behind a locked adapter until the CM unlocks it.
        let dock = Route::ROOT.downstream(1).unwrap();
        assert_eq!(m.resolve(dock), Err((CfgError::Lock, 1)));
        m.routers[0].ports[1].cfg[4] &= !AdpCs4::LCK.mask();
        assert_eq!(m.resolve(dock), Ok(1));
        assert_eq!(
            m.resolve(Route::ROOT.downstream(3).unwrap()),
            Err((CfgError::PortNotConnected, 3))
        );
        assert_eq!(
            m.resolve(Route::ROOT.downstream(6).unwrap()),
            Err((CfgError::NoSuchPort, 6))
        );
        // A router operation the model knows, and one it does not.
        let now = Instant::ZERO;
        m.write_switch(1, ROUTER_CS_26, RouterOp::BufferAlloc as u32 | 1 << 31, now);
        assert_eq!(m.routers[1].sw[ROUTER_CS_25 as usize], 4);
        m.write_switch(1, ROUTER_CS_26, 0x22 | 1 << 31, now);
        assert_ne!(m.routers[1].sw[ROUTER_CS_26 as usize] & (1 << 30), 0);
        // DP resources: allocated once.
        m.write_switch(0, ROUTER_CS_25, 10, now);
        m.write_switch(
            0,
            ROUTER_CS_26,
            RouterOp::AllocDpResource as u32 | 1 << 31,
            now,
        );
        assert_eq!(m.routers[0].sw[ROUTER_CS_26 as usize] >> 24 & 0x3f, 0);
        m.write_switch(0, ROUTER_CS_25, 10, now);
        m.write_switch(
            0,
            ROUTER_CS_26,
            RouterOp::AllocDpResource as u32 | 1 << 31,
            now,
        );
        assert_eq!(m.routers[0].sw[ROUTER_CS_26 as usize] >> 24 & 0x3f, 1);
        // Gone: reads float high.
        m.vanish();
        assert_eq!(m.mmio_read(&mut cx, 0x39640, Width::W32), 0xffff_ffff);
        assert_eq!(m.tick(&mut cx), None);
    }

    #[test]
    fn plug_and_unplug_change_the_tree() {
        let mut m = ThunderboltModel::new(ModelConfig {
            devices: vec![],
            ..ModelConfig::default()
        });
        assert!(m.plug(Route::ROOT, 3, &DeviceSpec::dock(), Instant::ZERO));
        assert!(
            !m.plug(Route::ROOT, 3, &DeviceSpec::dock(), Instant::ZERO),
            "occupied"
        );
        assert!(
            !m.plug(Route::ROOT, 4, &DeviceSpec::dock(), Instant::ZERO),
            "secondary lane"
        );
        assert!(!m.link_up(Route::ROOT, 3));
        let mut cx = Ctx::new(BusAddr(0));
        cx.set_now(Instant::ZERO + ms(5));
        m.tick(&mut cx);
        assert!(m.link_up(Route::ROOT, 3));
        // Hot plug is not enabled: no event yet.
        assert_eq!(m.stats().events, 0);
        assert!(m.unplug(Route::ROOT, 3));
        assert!(!m.unplug(Route::ROOT, 3));
    }

    #[test]
    fn lanes_bond_only_when_asked_in_order() {
        let mut m = ThunderboltModel::new(ModelConfig {
            devices: vec![(1, DeviceSpec::tbt3())],
            ..ModelConfig::default()
        });
        let now = Instant::ZERO;
        // Both lanes of a dual-lane link are up.
        assert_eq!(m.port_state(0, 2), thunderbolt::wire::PortState::Up);
        assert_eq!(m.port_state(1, 2), thunderbolt::wire::PortState::Up);
        let cs1 = 0x11u16;
        // LB before the target widths: a violation, and no bond.
        m.write_port(0, 1, cs1, 0xc | 1 << 4 | 1 << 15, now);
        assert!(!m.routers[0].ports[1].bonded);
        assert_eq!(m.violations().len(), 1);
        m.write_port(0, 1, cs1, 0xc | 1 << 4, now);
        for (r, p) in [(1, 1), (1, 2), (0, 1), (0, 2)] {
            m.write_port(r, p, cs1, 0xc | 3 << 4, now);
        }
        m.write_port(0, 1, cs1, 0xc | 3 << 4 | 1 << 15, now);
        assert!(m.routers[0].ports[1].bonded);
        assert_eq!(m.read_port(1, 1, cs1, now) >> 20 & 0x3f, 2);
        assert_eq!(m.violations().len(), 1);
    }

    /// What a correct connection manager never does is recorded: DP
    /// capabilities before the CM handshake, a DP IN enabled without its
    /// resource or exchanged capabilities, USB3 bandwidth outside the CM
    /// request, a TMU rate without time disruption, a downstream link
    /// controller marked upstream, the xHCI before PCIe.
    #[test]
    fn wrong_sequences_are_violations() {
        use thunderbolt::wire::config::{
            ADP_DP_CS_0, ADP_USB3_CS_2, DP_REMOTE_CAP, TB_LC_LINK_REQ, TB_LC_SX_CTRL, TMU_RTR_CS_3,
        };
        let mut m = ThunderboltModel::new(ModelConfig {
            devices: vec![(1, DeviceSpec::dock()), (3, DeviceSpec::tbt3())],
            ..ModelConfig::default()
        });
        let now = Instant::ZERO;
        let n = |m: &ThunderboltModel| m.violations().len();
        // Dock DP OUT 9: remote caps with no handshake.
        m.write_port(1, 9, 0x10 + DP_REMOTE_CAP, 0x2200, now);
        assert_eq!(n(&m), 1);
        // Host DP IN 10: enabled with no resource and no remote caps.
        m.write_port(0, 10, 0x10 + ADP_DP_CS_0, 3 << 30 | 9 << 16, now);
        assert_eq!(n(&m), 3);
        // Host USB3 down 8: allocation without CMR.
        m.write_port(0, 8, 0x10 + ADP_USB3_CS_2, 100, now);
        assert_eq!(n(&m), 4);
        // Dock TMU rate without time disruption (and before the post time).
        m.write_switch(1, TMU_CAP + TMU_RTR_CS_3, 16 << 16, now);
        assert_eq!(n(&m), 6);
        // Titan Ridge (router 2): its downstream link controller marked
        // upstream; the xHCI connected with no PCIe tunnel.
        let lc1 = LC_CAP + 0x20 + 0x100;
        m.write_lc(2, lc1 + TB_LC_SX_CTRL, 0, 1 << 30 | 1 << 16, now);
        assert_eq!(n(&m), 7);
        m.write_lc(2, LC_CAP + 0x20 + TB_LC_LINK_REQ, 0, 1 << 31, now);
        assert_eq!(n(&m), 8);
        // And nothing streams.
        assert!(m.dp_stream(0, 10).is_none());
    }
}
