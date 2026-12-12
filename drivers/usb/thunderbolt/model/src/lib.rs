//! A software USB4 host: the NHI's registers and hop-0 rings, and behind
//! them a tree of USB4 routers answering the control channel, for testing
//! `pure-thunderbolt` under `pure-sim`.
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
//! allocation operation), adapters (lane adapters with PHY and USB4 port
//! capabilities and their state, lock and hot-plug enable; PCIe and USB3
//! adapters with their enables, LTSSM and bandwidth registers), path
//! tables, and the control-channel answers: reads, writes, the errors
//! for an unreachable, locked or missing adapter, plug events (sent only
//! once the reporting router has hot plug enabled) and notifications.
//!
//! The model decodes packets with the driver's `wire` codecs but answers
//! from its own state. Device-level faults come from [`ModelConfig`] and
//! [`ThunderboltModel::inject`]; topology changes from
//! [`ThunderboltModel::plug`] and [`ThunderboltModel::unplug`].

use core::time::Duration;
use std::collections::VecDeque;

use hw::PciId;
use hw::time::{ms, us};
use sim::pci::ConfigBytes;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Instant, Presence, Width};

use thunderbolt::regs::{self, BAR0_SIZE, MAX_HOPS};
use thunderbolt::wire::config::{
    ADP_PCIE_CS_0, ADP_USB3_CS_1, ADP_USB3_CS_2, ADP_USB3_CS_4, AdapterHeader, AdapterType, AdpCs4,
    AdpCs5, Hop, LANE_ADP_CS_1, PORT_CS_19, PortCs19, PortState, ROUTER_CS_5, ROUTER_CS_6,
    ROUTER_CS_9, ROUTER_CS_25, ROUTER_CS_26, RouterCs26, RouterHeader, port_cap_id,
};
use thunderbolt::wire::ctl::{
    self as wctl, Address, CfgError, ErrorPkg, EventPkg, FRAME_SIZE, Header, Packet, PkgType, Space,
};
use thunderbolt::wire::desc::{DESC_SIZE, Desc, RING_DESC_COMPLETED};
use thunderbolt::wire::route::Route;
use thunderbolt::wire::usb4::{RouterOp, ba_entry, ba_index};

/// Dwords of router configuration space modelled.
const SWITCH_DWORDS: usize = 0x60;
/// Dwords of adapter configuration space modelled.
const PORT_DWORDS: usize = 0x40;
/// Where the first adapter capability sits.
const CAP0: u16 = 0x10;
/// Where a lane adapter's USB4 port capability sits.
const CAP_USB4: u16 = 0x20;
/// Where the router capability list starts (a TMU capability, then a
/// link-controller VSE).
const ROUTER_CAP0: u16 = 0x30;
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
    /// Routers below its downstream USB4 port (adapter 3), at power on.
    pub below: Option<Box<DeviceSpec>>,
}

impl DeviceSpec {
    /// A USB4 dock: adapters 1-2 upstream USB4 port, 3-4 downstream USB4
    /// port, 5 PCIe up, 6 PCIe down, 7 USB3 up, 8 USB3 down.
    #[must_use]
    pub fn dock() -> Self {
        Self {
            vendor: 0x8087,
            device: 0x0b26,
            usb4_version: 1,
            xhci: false,
            below: None,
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

#[derive(Debug, Clone)]
struct Adapter {
    kind: AdapterType,
    cfg: Vec<u32>,
    hops: Vec<[u32; 2]>,
    /// For a downstream lane adapter: the router attached, its link.
    child: Option<usize>,
    link: Link,
    /// Secondary lane of a dual link (reports disabled).
    secondary: bool,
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
}

fn adapter(kind: AdapterType, n: u8, secondary: bool) -> Adapter {
    let mut cfg = vec![0u32; PORT_DWORDS];
    if kind != AdapterType::Inactive {
        let h = AdapterHeader {
            vendor_id: 0x8087,
            device_id: 0x0b26,
            first_cap_offset: CAP0 as u8,
            kind: kind.raw(),
            port_number: n,
            nfc_credits: if kind == AdapterType::Lane {
                LANE_BUFFERS << 20 | AdpCs4::LCK.mask()
            } else {
                7 << 20
            },
            max_in_hop_id: MAX_HOP_ID,
            max_out_hop_id: MAX_HOP_ID,
            ..AdapterHeader::default()
        };
        cfg[..8].copy_from_slice(&h.encode());
        // Hot plug starts disabled.
        cfg[5] |= AdpCs5::DHP.mask();
    }
    match kind {
        AdapterType::Lane => {
            // PHY at CAP0 (next CAP_USB4 on the primary lane, which has a
            // USB4 port capability; none on the secondary).
            let next = if secondary { 0 } else { CAP_USB4 as u32 };
            cfg[CAP0 as usize] = next | u32::from(port_cap_id::PHY) << 8;
            if !secondary {
                cfg[CAP_USB4 as usize] = u32::from(port_cap_id::USB4) << 8;
            }
        }
        AdapterType::PcieDown
        | AdapterType::PcieUp
        | AdapterType::Usb3Down
        | AdapterType::Usb3Up => {
            cfg[CAP0 as usize] = u32::from(port_cap_id::ADAP) << 8;
            if matches!(kind, AdapterType::Usb3Down | AdapterType::Usb3Up) {
                cfg[(CAP0 + ADP_USB3_CS_4) as usize] = 1 << 12; // MSLR 20G
            }
        }
        _ => {}
    }
    let mut hops = vec![[0u32; 2]; usize::from(MAX_HOP_ID) + 1];
    // HopID 0 carries the control path's credits on USB4 lane adapters.
    hops[0] = Hop {
        initial_credits: 2,
        ..Hop::default()
    }
    .encode();
    Adapter {
        kind,
        cfg,
        hops,
        child: None,
        link: Link::Unplugged,
        secondary,
    }
}

fn host_router(usb4_version: u8) -> Router {
    use AdapterType::{Inactive, Lane, Nhi, PcieDown, Usb3Down};
    let layout = [
        (Inactive, false),
        (Lane, false),
        (Lane, true),
        (Lane, false),
        (Lane, true),
        (Nhi, false),
        (PcieDown, false),
        (PcieDown, false),
        (Usb3Down, false),
        (Usb3Down, false),
    ];
    router(0x8086, 0x9a1b, usb4_version, &layout, 5, false)
}

fn device_router(spec: &DeviceSpec) -> Router {
    use AdapterType::{Inactive, Lane, PcieDown, PcieUp, Usb3Down, Usb3Up};
    let layout = [
        (Inactive, false),
        (Lane, false),
        (Lane, true),
        (Lane, false),
        (Lane, true),
        (PcieUp, false),
        (PcieDown, false),
        (Usb3Up, false),
        (Usb3Down, false),
    ];
    let mut r = router(
        spec.vendor,
        spec.device,
        spec.usb4_version,
        &layout,
        1,
        spec.xhci,
    );
    r.spec = spec.clone();
    r
}

fn router(
    vendor: u16,
    device: u16,
    usb4: u8,
    layout: &[(AdapterType, bool)],
    upstream: u8,
    xhci: bool,
) -> Router {
    let mut sw = vec![0u32; SWITCH_DWORDS];
    let h = RouterHeader {
        vendor_id: vendor,
        device_id: device,
        first_cap_offset: ROUTER_CAP0 as u8,
        max_port_number: (layout.len() - 1) as u8,
        revision: 1,
        thunderbolt_version: usb4 << 5,
        ..RouterHeader::default()
    };
    sw[..5].copy_from_slice(&h.encode());
    // TMU capability, then a link-controller VSE (long header) ending the list.
    sw[ROUTER_CAP0 as usize] = 0x40 | 3 << 8;
    sw[0x40] = 5 << 8 | 6 << 16;
    sw[0x41] = 0;
    if xhci {
        sw[ROUTER_CS_6 as usize] |= 1 << 18;
    }
    let ports = layout
        .iter()
        .enumerate()
        .map(|(n, (k, sec))| adapter(*k, n as u8, *sec))
        .collect();
    Router {
        spec: DeviceSpec {
            vendor,
            device,
            usb4_version: usb4,
            xhci,
            below: None,
        },
        sw,
        ports,
        upstream,
        parent: None,
        alive: true,
    }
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
            routers: vec![host_router(cfg.host_usb4_version)],
            outbox: VecDeque::new(),
            faults: Vec::new(),
            drop: 0,
            corrupt: 0,
            stats: Stats::default(),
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
        let mut r = device_router(spec);
        r.parent = Some((parent, port));
        let id = self.routers.len();
        self.routers.push(r);
        // The upstream lane of the new router is up when its link is.
        let up = &mut self.routers[id].ports[1];
        up.link = link;
        let p = &mut self.routers[parent].ports[usize::from(port)];
        p.child = Some(id);
        p.link = link;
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
            if a.cfg[4] & AdpCs4::LCK.mask() != 0 || self.has(Fault::StuckLock) {
                return Err((CfgError::Lock, p));
            }
            cur = child;
        }
        Ok(cur)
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

    fn event(&mut self, id: usize, port: u8, unplug: bool) {
        let hp_enabled = self.routers[id].ports[usize::from(port)].cfg[5] & AdpCs5::DHP.mask() == 0;
        if !self.enumerated(id) || !hp_enabled {
            return;
        }
        let ev = EventPkg {
            header: Header::reply(self.route_of(id)),
            port,
            unplug,
        };
        self.outbox
            .push_back((PkgType::Event, ev.encode().to_vec()));
        self.stats.events += 1;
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

    // -----------------------------------------------------------------
    // Router behaviour
    // -----------------------------------------------------------------

    /// Reset router `id` and everything below it to power-on state, with
    /// its links training until `until`.
    fn reset_router(&mut self, id: usize, until: Instant) {
        let fresh = if id == 0 {
            host_router(self.cfg.host_usb4_version)
        } else {
            device_router(&self.routers[id].spec)
        };
        let r = &mut self.routers[id];
        r.sw = fresh.sw;
        for (n, a) in r.ports.iter_mut().enumerate() {
            let f = &fresh.ports[n];
            a.cfg.clone_from(&f.cfg);
            a.hops.clone_from(&f.hops);
            if a.child.is_some() {
                a.link = Link::Training(until);
            }
        }
        if id != 0 {
            r.ports[1].link = Link::Training(until);
        }
        let children: Vec<usize> = r.ports.iter().filter_map(|a| a.child).collect();
        for c in children {
            self.reset_router(c, until);
        }
    }

    fn port_state(a: &Adapter) -> PortState {
        if a.secondary {
            return PortState::Disabled;
        }
        match a.link {
            Link::Unplugged => PortState::Unplugged,
            Link::Training(_) => PortState::Connecting,
            Link::Up => PortState::Up,
        }
    }

    fn read_port(&self, id: usize, port: u8, offset: u16) -> u32 {
        let a = &self.routers[id].ports[usize::from(port)];
        let mut v = a.cfg.get(usize::from(offset)).copied().unwrap_or(0);
        match a.kind {
            AdapterType::Lane if offset == CAP0 + LANE_ADP_CS_1 => {
                // Gen 3, single lane, state.
                v = (v & !(0xf << 26 | 0x3f << 20 | 0xf << 16))
                    | 0x4 << 16
                    | 1 << 20
                    | u32::from(Self::port_state(a).raw()) << 26;
            }
            AdapterType::PcieDown | AdapterType::PcieUp if offset == CAP0 + ADP_PCIE_CS_0 => {
                // LTSSM: Detect until enabled, then L0.
                let l0 = v & (1 << 31) != 0;
                v = (v & !(0xf << 25)) | if l0 { 6 << 25 } else { 0 };
            }
            _ => {}
        }
        v
    }

    fn write_port(&mut self, id: usize, port: u8, offset: u16, value: u32, now: Instant) {
        let kind = self.routers[id].ports[usize::from(port)].kind;
        let o = usize::from(offset);
        let old = self.routers[id].ports[usize::from(port)].cfg[o];
        // Header: only ADP_CS_4's NFC buffers and lock, ADP_CS_5's LCA and DHP.
        let rw: u32 = match offset {
            0..=3 | 6 | 7 => 0,
            4 => 0x3ff | AdpCs4::LCK.mask(),
            5 => 0xffc0_0000,
            // Capability headers are read only.
            o if o == CAP0 || (kind == AdapterType::Lane && o == CAP_USB4) => 0xffff_0000,
            _ => !0,
        };
        let new = (old & !rw) | (value & rw);
        self.routers[id].ports[usize::from(port)].cfg[o] = new;
        // Enabling hot plug on an adapter whose link is already up reports it.
        if kind == AdapterType::Lane
            && offset == 5
            && old & AdpCs5::DHP.mask() != 0
            && new & AdpCs5::DHP.mask() == 0
        {
            let a = &self.routers[id].ports[usize::from(port)];
            if a.link == Link::Up && a.child.is_some() {
                self.event(id, port, false);
            }
        }
        match kind {
            AdapterType::Lane if offset == CAP_USB4 + PORT_CS_19 => {
                let was = PortCs19(old).is_set(PortCs19::DPR);
                let is = PortCs19(new).is_set(PortCs19::DPR);
                if was && !is {
                    self.stats.port_resets += 1;
                    // The port comes back locked with its link retraining;
                    // whatever is below resets with it.
                    let until = now + self.cfg.train;
                    let a = &mut self.routers[id].ports[usize::from(port)];
                    a.cfg[4] |= AdpCs4::LCK.mask();
                    if let Some(c) = a.child {
                        a.link = Link::Training(until);
                        self.reset_router(c, until);
                    }
                }
            }
            AdapterType::Usb3Down | AdapterType::Usb3Up if offset == CAP0 + ADP_USB3_CS_2 => {
                // HCA follows CMR.
                let cmr = new & (1 << 31);
                let a = &mut self.routers[id].ports[usize::from(port)];
                let cs1 = &mut a.cfg[usize::from(CAP0 + ADP_USB3_CS_1)];
                *cs1 = (*cs1 & !(1 << 31)) | cmr;
            }
            _ => {}
        }
    }

    fn write_switch(&mut self, id: usize, offset: u16, value: u32) {
        let usb4 = self.routers[id].spec.usb4_version > 0;
        let o = usize::from(offset);
        match offset {
            // Vendor/device, capability offset: read only.
            0 => {}
            1 => {
                // Upstream adapter, depth (the max adapter and revision are read only).
                let r = &mut self.routers[id].sw[1];
                *r = (*r & 0xff0f_c0ff) | (value & 0x00f0_3f00);
            }
            ROUTER_CS_5 => {
                self.routers[id].sw[o] = value;
                if usb4 && !self.has(Fault::NeverReady) {
                    self.routers[id].sw[ROUTER_CS_6 as usize] |= 1 << 24;
                }
                if value & (1 << 31) != 0 {
                    self.routers[id].sw[ROUTER_CS_6 as usize] |= 1 << 25;
                }
            }
            ROUTER_CS_6 => {}
            ROUTER_CS_26 => {
                if value & (1 << 31) != 0 {
                    self.router_op(id, value as u16);
                }
            }
            _ => {
                if let Some(w) = self.routers[id].sw.get_mut(o) {
                    *w = value;
                }
            }
        }
    }

    fn router_op(&mut self, id: usize, opcode: u16) {
        let r = &mut self.routers[id];
        if self.faults.contains(&Fault::RouterOpUnsupported)
            || opcode != RouterOp::BufferAlloc as u16
        {
            r.sw[ROUTER_CS_26 as usize] = RouterCs26(0)
                .with(RouterCs26::OPCODE, u32::from(opcode))
                .with(RouterCs26::ONS, 1)
                .raw();
            return;
        }
        let mut entries = vec![
            ba_entry(ba_index::MAX_USB3, 109),
            ba_entry(ba_index::MIN_DP_AUX, 1),
            ba_entry(ba_index::MIN_DP_MAIN, 18),
            ba_entry(ba_index::MAX_PCIE, 32),
        ];
        if id == 0 {
            entries.push(ba_entry(ba_index::MAX_HI, 16));
        }
        for (i, e) in entries.iter().enumerate() {
            r.sw[ROUTER_CS_9 as usize + i] = *e;
        }
        r.sw[ROUTER_CS_25 as usize] = entries.len() as u32;
        r.sw[ROUTER_CS_26 as usize] = u32::from(opcode);
    }

    fn write_hop(&mut self, id: usize, port: u8, index: usize, half: usize, value: u32) {
        let never = self.has(Fault::HopsNeverDrain);
        let a = &mut self.routers[id].ports[usize::from(port)];
        let Some(h) = a.hops.get_mut(index) else {
            return;
        };
        h[half] = value;
        // Disabling an entry drains it at once (or never, by fault).
        let mut hop = Hop::decode(*h);
        hop.pending = never && !hop.enable;
        *h = hop.encode();
    }

    // -----------------------------------------------------------------
    // Control packets
    // -----------------------------------------------------------------

    fn answer(&mut self, kind: PkgType, words: Vec<u32>) {
        if self.drop > 0 {
            self.drop -= 1;
            self.stats.dropped += 1;
            return;
        }
        self.outbox.push_back((kind, words));
    }

    fn error_answer(&mut self, route: Route, code: CfgError, port: u8) {
        let e = ErrorPkg {
            header: Header::reply(route),
            error: code,
            port,
            pg: 0,
        };
        self.answer(PkgType::Error, e.encode().to_vec());
    }

    fn handle_packet(&mut self, p: &Packet, now: Instant) {
        self.stats.requests += 1;
        let Some(h) = p.header() else { return };
        let route = h.route;
        match p.kind() {
            PkgType::Error => {
                if p.error().is_some_and(|e| e.error == CfgError::AckPlugEvent) {
                    self.stats.plug_acks += 1;
                }
                return;
            }
            PkgType::NotifyAck => {
                self.stats.notify_acks += 1;
                return;
            }
            PkgType::Read | PkgType::Write => {}
            _ => return,
        }
        let id = match self.resolve(route) {
            Ok(id) => id,
            Err((code, port)) => return self.error_answer(route, code, port),
        };
        let Some(addr) = p.address() else { return };
        let len = usize::from(addr.length);
        let mut reply_hdr = Header::reply(route);
        if id == 0 && self.has(Fault::Malformed) {
            reply_hdr.unknown = 0;
        }
        let reply_port = match addr.space {
            Space::Switch => self.routers[id].upstream,
            _ => addr.port,
        };
        // An adapter that does not exist, or has no configuration space.
        if matches!(addr.space, Space::Port | Space::Hops) {
            let kind = self.routers[id]
                .ports
                .get(usize::from(addr.port))
                .map(|a| a.kind);
            match kind {
                None => return self.error_answer(route, CfgError::NoSuchPort, addr.port),
                Some(AdapterType::Inactive) => {
                    return self.error_answer(route, CfgError::InvalidConfigSpace, addr.port);
                }
                Some(_) => {}
            }
        }
        let limit = match addr.space {
            Space::Switch => SWITCH_DWORDS,
            Space::Port => PORT_DWORDS,
            Space::Hops => 2 * (usize::from(MAX_HOP_ID) + 1),
            Space::Counters => 0x100,
        };
        if usize::from(addr.offset) + len > limit {
            return self.error_answer(route, CfgError::InvalidConfigSpace, addr.port);
        }
        let back = Address {
            port: reply_port,
            ..addr
        };
        let mut words = reply_hdr.encode().to_vec();
        words.push(back.encode());
        if p.kind() == PkgType::Read {
            for i in 0..len {
                let off = addr.offset + i as u16;
                let v = match addr.space {
                    Space::Switch => self.routers[id].sw[usize::from(off)],
                    Space::Port => self.read_port(id, addr.port, off),
                    Space::Hops => {
                        let hop = &self.routers[id].ports[usize::from(addr.port)].hops;
                        hop[usize::from(off) / 2][usize::from(off) % 2]
                    }
                    Space::Counters => 0,
                };
                words.push(v);
            }
            self.answer(PkgType::Read, words);
        } else {
            let data = p.data().to_vec();
            for (i, v) in data.iter().enumerate() {
                let off = addr.offset + i as u16;
                match addr.space {
                    Space::Switch => self.write_switch(id, off, *v),
                    Space::Port => self.write_port(id, addr.port, off, *v, now),
                    Space::Hops => self.write_hop(
                        id,
                        addr.port,
                        usize::from(off) / 2,
                        usize::from(off) % 2,
                        *v,
                    ),
                    Space::Counters => {}
                }
            }
            self.answer(PkgType::Write, words);
        }
    }

    // -----------------------------------------------------------------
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
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let now = cx.now();
        if self.reset_until.is_some_and(|t| now >= t) {
            self.reset_until = None;
        }
        let next = self.train(now);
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
        m.write_switch(1, ROUTER_CS_26, RouterOp::BufferAlloc as u32 | 1 << 31);
        assert_eq!(m.routers[1].sw[ROUTER_CS_25 as usize], 4);
        m.write_switch(1, ROUTER_CS_26, 0x22 | 1 << 31);
        assert_ne!(m.routers[1].sw[ROUTER_CS_26 as usize] & (1 << 30), 0);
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
}
