//! The software connection manager (Linux `tb.c`, with the router and
//! adapter operations of `switch.c`, `usb4.c` and `cap.c` it calls).
//!
//! [`Domain`] owns the [`Topology`] (up to `R` routers of up to `P`
//! adapters) and up to `T` tunnels, and drives them over a [`Ctl`] the
//! caller lends each call:
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Domain::start`] | `tb_start()`: host router allocation, configuration, `tb_switch_add()`, `tb_switch_reset()` (USB4 v1 after a host reset) or a full scan |
//! | [`Domain::handle`] | `tb_handle_hotplug()` for a [`Hotplug`]; notifications are logged |
//! | [`Domain::process`] | the hotplug work queue: everything the channel has queued, then a rescan if events were lost |
//! | [`Domain::authorize`] / [`deauthorize`](Domain::deauthorize) | `tb_tunnel_pci()` / `tb_disconnect_pci()` (`approve_switch`/`disapprove_switch`) |
//! | [`Domain::tunnel_dp`] | `tb_tunnel_dp()` |
//! | [`Domain::suspend`] | `tb_suspend_noirq()` |
//! | [`Domain::stop`] | `tb_stop()` |
//!
//! Scanning (`tb_scan_port()`) enumerates a router below a lane adapter
//! whose link is up: unlock the parent's adapter, find the router's
//! upstream adapter, read its header and capabilities, write its
//! configuration (`tb_switch_configure()`, `usb4_switch_setup()`), read
//! its buffer allocation, every adapter and the TMU (`tb_switch_add()`),
//! link both ends and bond the lanes (`tb_configure_link()`), set the link
//! configured (USB4 port or link controller), enable the TMU
//! (`tb_enable_tmu()`), set the configuration valid, create the USB3
//! tunnel, add its DP IN resources, and scan below it; a DP OUT with a
//! monitor becomes a DP resource. Linux recurses; here a work list of
//! routers is drained in order.
//!
//! The link and TMU operations are in `link`, DisplayPort resources,
//! tunnels and bandwidth in `display`.

mod display;
mod link;

use hw::{Diag, DmaBuffer, Hal, Mmio, lifecycle, log};

use crate::ctl::{Ctl, Event, Hotplug};
use crate::ctrl::{Config, Timeouts};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait, is_no_config_space};
use crate::path::{deactivate_hop, tolerate};
use crate::tmu;
use crate::topology::{Port, PortRef, Router, RouterId, TB_PATH_MIN_HOPID, Topology};
use crate::tunnel::{self, Kind, Tunnel};
use crate::wire::config::{
    ADAPTER_HEADER_DWORDS, ADP_CS_4, ADP_CS_5, AdapterHeader, AdapterType, AdpCs4, AdpCs5,
    HOP_DWORDS, Hop, LANE_ADP_CS_1, LANE_SPEED_GEN3, LANE_SPEED_GEN4, LaneAdpCs1, PORT_CS_18,
    PORT_CS_19, PortCs18, PortCs19, PortState, ROUTER_CS_1, ROUTER_CS_5, ROUTER_CS_6, ROUTER_CS_9,
    ROUTER_CS_25, ROUTER_CS_26, ROUTER_HEADER_DWORDS, RouterCs5, RouterCs6, RouterCs26,
    RouterHeader, port_cap, port_cap_id, switch_cap_id, switch_next_cap, vse_cap_id,
};
use crate::wire::ctl::Space;
use crate::wire::route::{Route, TB_MAX_DEPTH, USB4_MAX_DEPTH};
use crate::wire::usb4::{Allowed, BufferAlloc, Credits, RouterFacts, RouterOp, USB4_DATA_DWORDS};

/// Capability lists are walked at most this far (an adversarial router
/// cannot loop the CM; Linux has no bound).
const MAX_CAPS: usize = 64;

/// Where the connection manager is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; nothing read.
    New,
    /// The host router is configured and hot plug events are handled
    /// (`hotplug_active`).
    Running,
    /// [`Domain::stop`] ran.
    Stopped,
    /// [`Domain::suspend`] put the routers to sleep.
    Suspended,
    /// The NHI vanished.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Running => Running,
        Stopped => Stopped,
        Suspended => Stopped,
        Failed => Failed,
    }
}

/// What one call changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Changes {
    /// Routers enumerated.
    pub added: u8,
    /// Routers removed.
    pub removed: u8,
    /// Tunnels activated.
    pub tunnels_up: u8,
    /// Tunnels torn down.
    pub tunnels_down: u8,
    /// Events were lost and the whole domain was rescanned.
    pub rescanned: bool,
    /// DisplayPort tunnels still waiting for the graphics driver to read
    /// the DPRX capabilities: call [`Domain::process`] again after
    /// [`Timeouts::dprx_poll`](crate::Timeouts::dprx_poll).
    pub dp_pending: u8,
}

impl Changes {
    fn add(&mut self, o: Self) {
        self.added = self.added.saturating_add(o.added);
        self.removed = self.removed.saturating_add(o.removed);
        self.tunnels_up = self.tunnels_up.saturating_add(o.tunnels_up);
        self.tunnels_down = self.tunnels_down.saturating_add(o.tunnels_down);
        self.rescanned |= o.rescanned;
        self.dp_pending = self.dp_pending.max(o.dp_pending);
    }
}

/// A domain: its routers and tunnels.
#[derive(Debug)]
pub struct Domain<const R: usize, const P: usize, const T: usize> {
    topo: Topology<R, P>,
    tunnels: [Option<Tunnel>; T],
    timeouts: Timeouts,
    allowed: Allowed,
    cm_id: u8,
    root: Option<RouterId>,
    hotplug_active: bool,
    /// A DP OUT with a monitor was found while scanning: look for DP
    /// tunnels once the event in hand is handled (Linux queues a hot plug).
    dp_scan_found: bool,
    state: State,
}

/// Is `e` the NHI going away (to be passed on from wherever Linux would
/// only warn)?
fn is_gone(e: &Error) -> bool {
    matches!(e, Error::Gone)
}

impl<const R: usize, const P: usize, const T: usize> Domain<R, P, T> {
    /// An empty domain with `cfg`'s bounds and policy. Touches nothing.
    #[must_use]
    pub fn new(cfg: &Config) -> Self {
        Self {
            topo: Topology::new(),
            tunnels: [None; T],
            timeouts: cfg.timeouts,
            allowed: cfg.allowed,
            cm_id: cfg.domain_index,
            root: None,
            hotplug_active: false,
            dp_scan_found: false,
            state: State::New,
        }
    }

    /// The routers.
    #[must_use]
    pub const fn topology(&self) -> &Topology<R, P> {
        &self.topo
    }
    /// The host router.
    #[must_use]
    pub const fn root(&self) -> Option<RouterId> {
        self.root
    }
    /// The tunnels.
    pub fn tunnels(&self) -> impl Iterator<Item = &Tunnel> {
        self.tunnels.iter().flatten()
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The router at `route`.
    #[must_use]
    pub fn find(&self, route: Route) -> Option<RouterId> {
        self.topo.find(route)
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        if is_gone(&e) {
            self.hotplug_active = false;
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        e
    }

    // ---------------------------------------------------------------
    // Start, stop
    // ---------------------------------------------------------------

    /// Bring up the host router (`tb_start(tb, reset)`): allocate,
    /// configure and add it; then, if the NHI reset the host router
    /// (`reset`) and it is USB4, reset its adapters if it is USB4 v1
    /// (v2 and later were reset whole by the NHI) and let plug events
    /// find what is connected; otherwise scan for what boot firmware left
    /// connected. USB3 tunnels go up for whatever was found; from then on
    /// plug events are handled.
    pub async fn start<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        reset: bool,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        match self.start_inner(hal, ctl, reset).await {
            Ok(c) => Ok(c),
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn start_inner<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        reset: bool,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.state != State::New {
            return Err(Invalid::State.into());
        }
        let router = self.alloc_router(hal, ctl, Route::ROOT, None).await?;
        let root = self.topo.insert(router).ok_or(Invalid::TopologyFull)?;
        self.root = Some(root);
        self.configure_router(hal, ctl, root).await?;
        self.add_router(hal, ctl, root).await?;
        // "To support highest CLx state, we set host router's TMU to
        // Normal mode", and enable it if it is off.
        tmu::configure(&mut self.topo, root, tmu::Mode::LowRes)?;
        let r = tmu::enable(hal, ctl, &mut self.topo, root).await;
        tolerate(hal, Wait::Tmu { route: Route::ROOT }, r)?;
        let usb4 = self.router(root)?.header.usb4_version();
        let mut changes = Changes::default();
        // "Boot firmware might have created tunnels of its own. Since we
        // cannot be sure they are usable for us, tear them down and reset
        // the ports to handle it as new hotplug for USB4 v1 routers."
        let discover = !(reset && usb4 > 0);
        if !discover && usb4 == 1 {
            self.reset_host(hal, ctl, root).await?;
        }
        if discover {
            changes.add(self.scan_below(hal, ctl, root).await?);
        }
        changes.add(self.create_usb3_tunnels(hal, ctl, root).await?);
        self.add_dp_resources(hal, ctl, root).await?;
        self.hotplug_active = true;
        lifecycle::enter(hal, &mut self.state, State::Running);
        changes.add(self.after_events(hal, ctl).await?);
        Ok(changes)
    }

    /// What a queued hot plug of a DP OUT found while scanning would do
    /// once handled (`tb_queue_hotplug()` from `tb_scan_port()`): look for
    /// DP tunnels. Then how many DP tunnels wait for their DPRX read.
    async fn after_events<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        if self.dp_scan_found && self.hotplug_active {
            self.dp_scan_found = false;
            changes.add(self.tunnel_dp(hal, ctl).await?);
        }
        changes.dp_pending = self.dp_waiting();
        Ok(changes)
    }

    /// DP tunnels waiting for their DPRX read.
    fn dp_waiting(&self) -> u8 {
        self.tunnels().filter(|t| t.dp.dprx_until.is_some()).count() as u8
    }

    /// `tb_stop()`: PCIe, USB3 and active DP tunnels stay up (devices keep
    /// working across a driver unload; a DP tunnel still waiting for its
    /// DPRX read is torn down); after a host reset, Thunderbolt 3 devices
    /// directly below the host get a downstream port reset so they see the
    /// disconnect. Then the topology is forgotten.
    pub async fn stop<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        host_reset: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.hotplug_active = false;
        for i in 0..T {
            let Some(mut t) = self.tunnels[i] else {
                continue;
            };
            if t.kind == Kind::Dp && !t.active {
                let r = tunnel::deactivate(hal, ctl, &self.timeouts, &mut self.topo, &mut t).await;
                t.free(&mut self.topo);
                self.tunnels[i] = None;
                r?;
            }
        }
        if host_reset && let Some(root) = self.root {
            let n = self.router(root)?.header.max_port_number;
            for p in 1..=n {
                let target = {
                    let r = self.router(root)?;
                    let port = r.port(p).ok_or(Invalid::Router(root))?;
                    let below = port.remote.and_then(|rem| self.topo.get(rem.router));
                    port.is_lane() && below.is_some_and(|b| !b.is_usb4())
                };
                if target {
                    let r = self.port_reset(hal, ctl, PortRef::new(root, p)).await;
                    tolerate(hal, Wait::PortReset { port: p }, r)?;
                }
            }
        }
        self.topo = Topology::new();
        self.tunnels = [None; T];
        self.root = None;
        lifecycle::enter(hal, &mut self.state, State::Stopped);
        Ok(())
    }

    // ---------------------------------------------------------------
    // Events
    // ---------------------------------------------------------------

    /// Handle one event the channel queued (`tb_handle_hotplug()` for a
    /// plug or unplug; `tb_handle_dp_bandwidth_request()` for a DP
    /// bandwidth notification; other notifications are logged, as the
    /// software CM does for every code it does not use).
    pub async fn handle<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        ev: Event,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = match ev {
            Event::Hotplug(h) => self.hotplug(hal, ctl, h).await,
            Event::Notification(n) if n.error == crate::wire::ctl::CfgError::DpBw => {
                self.dp_bandwidth_request(hal, ctl, n.route, n.port).await
            }
            Event::Notification(n) => {
                log!(
                    hal,
                    Debug,
                    "notification {:?} from {}:{}",
                    n.error,
                    n.route,
                    n.port
                );
                Ok(Changes::default())
            }
        };
        let r = match r {
            Ok(mut c) => self.after_events(hal, ctl).await.map(|a| {
                c.add(a);
                c
            }),
            Err(e) => Err(e),
        };
        r.map_err(|e| self.fail(hal, e))
    }

    /// Drain the channel: every frame received, every queued event
    /// handled in order; if events were lost (the queue overflowed),
    /// rescan the whole domain afterwards. Then every DP tunnel waiting
    /// for its DPRX read is looked at once ([`Changes::dp_pending`] says
    /// how many still wait).
    pub async fn process<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        ctl.pump(hal)?;
        while let Some(ev) = ctl.take_event() {
            changes.add(self.handle(hal, ctl, ev).await?);
            ctl.pump(hal)?;
        }
        if ctl.take_events_lost() > 0 {
            changes.add(self.rescan(hal, ctl).await.map_err(|e| self.fail(hal, e))?);
            changes.rescanned = true;
        }
        if self.hotplug_active {
            changes.add(
                self.poll_dprx(hal, ctl)
                    .await
                    .map_err(|e| self.fail(hal, e))?,
            );
        }
        changes.dp_pending = self.dp_waiting();
        Ok(changes)
    }

    async fn hotplug<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        ev: Hotplug,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if !ev.acked {
            log!(
                hal,
                Warn,
                "could not ack plug event on {}:{}",
                ev.route,
                ev.port
            );
        }
        // "during init, suspend or shutdown"
        if !self.hotplug_active {
            return Ok(Changes::default());
        }
        let Some(id) = self.topo.find(ev.route) else {
            log!(
                hal,
                Warn,
                "hotplug event from non existent switch {}:{} (unplug: {})",
                ev.route,
                ev.port,
                ev.unplug
            );
            return Ok(Changes::default());
        };
        let r = self.router(id)?;
        if ev.port > r.header.max_port_number {
            log!(
                hal,
                Warn,
                "hotplug event from non existent port {}:{} (unplug: {})",
                ev.route,
                ev.port,
                ev.unplug
            );
            return Ok(Changes::default());
        }
        if r.is_upstream(ev.port) {
            return Ok(Changes::default());
        }
        let at = PortRef::new(id, ev.port);
        let port = *self.topo.port(at).ok_or(Invalid::Router(id))?;
        if ev.unplug {
            if let Some(remote) = port.remote {
                return self.unplug(hal, ctl, at, remote.router).await;
            }
            if port.is_dp() {
                return self.dp_resource_unavailable(hal, ctl, at).await;
            }
            if ev.port == 0 {
                // "xHCI disconnect request"
                self.xhci_connect(hal, ctl, id, false).await?;
                return Ok(Changes::default());
            }
            log!(
                hal,
                Debug,
                "got unplug event for disconnected port {}:{}, ignoring",
                ev.route,
                ev.port
            );
            return Ok(Changes::default());
        }
        if port.remote.is_some() {
            log!(
                hal,
                Debug,
                "got plug event for connected port {}:{}, ignoring",
                ev.route,
                ev.port
            );
            return Ok(Changes::default());
        }
        if ev.port == 0 {
            if self.router(id)?.authorized {
                // "xHCI connect request"
                let r = self.xhci_connect(hal, ctl, id, true).await;
                tolerate(hal, Wait::Xhci { route: ev.route }, r)?;
            }
            return Ok(Changes::default());
        }
        if port.is_lane() {
            return self.scan_port_and_below(hal, ctl, at).await;
        }
        if port.is_dp() {
            return self.dp_resource_available(hal, ctl, at).await;
        }
        Ok(Changes::default())
    }

    /// A router (and everything below it) went away (`tb_handle_hotplug()`
    /// unplug: `tb_sw_set_unplugged()`, `tb_free_invalid_tunnels()`, the
    /// DP resources below gone, `tb_switch_unconfigure_link()` on the
    /// parent's end, `tb_switch_remove()`; then another DP pairing may be
    /// possible). The router's TMU and lane bonding need no undoing: its
    /// end is unreachable and Linux's attempts fail before touching the
    /// parent.
    async fn unplug<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        gone: RouterId,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        let mut sub = [0 as RouterId; R];
        let n = self.topo.subtree(gone, &mut sub);
        for id in &sub[..n] {
            if let Some(r) = self.topo.get_mut(*id) {
                r.unplugged = true;
            }
        }
        changes.tunnels_down = self.free_invalid_tunnels(hal, ctl).await?;
        let route = self.router(gone)?.route;
        self.unconfigure_link(hal, ctl, at, route).await?;
        for id in &sub[..n] {
            self.topo.remove(*id);
            changes.removed += 1;
        }
        self.unlink(at);
        self.recalc_estimated(hal, ctl).await?;
        changes.add(self.tunnel_dp(hal, ctl).await?);
        Ok(changes)
    }

    fn unlink(&mut self, at: PortRef) {
        let dual = self.topo.port(at).and_then(|p| p.dual);
        if let Some(p) = self.topo.port_mut(at) {
            p.remote = None;
        }
        if let Some(d) = dual
            && let Some(p) = self.topo.port_mut(PortRef::new(at.router, d))
        {
            p.remote = None;
        }
    }

    /// Tear down every tunnel through a router that is gone
    /// (`tb_free_invalid_tunnels()`). Returns how many.
    async fn free_invalid_tunnels<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<u8>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut n = 0;
        for i in 0..T {
            let Some(t) = self.tunnels[i] else {
                continue;
            };
            if !t.is_invalid(&self.topo) {
                continue;
            }
            self.deactivate_and_free(hal, ctl, i).await?;
            n += 1;
        }
        Ok(n)
    }

    /// Check every primary downstream lane adapter's link against what
    /// the topology says, and handle the difference as the plug or unplug
    /// event that was lost.
    async fn rescan<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        for id in 0..R as RouterId {
            let Some(r) = self.topo.get(id) else { continue };
            let route = r.route;
            for p in 1..=r.header.max_port_number {
                let Some(r) = self.topo.get(id) else { break };
                let Some(port) = r.port(p).copied() else {
                    break;
                };
                if !port.is_lane() || port.link_nr != 0 || r.is_upstream(p) || port.cap_phy == 0 {
                    continue;
                }
                let up = self.port_state(hal, ctl, route, &port).await?.is_up();
                let ev = match (port.remote.is_some(), up) {
                    (true, false) => Some(true),
                    (false, true) => Some(false),
                    _ => None,
                };
                if let Some(unplug) = ev {
                    let h = Hotplug {
                        route,
                        port: p,
                        unplug,
                        acked: true,
                    };
                    changes.add(self.hotplug(hal, ctl, h).await?);
                }
            }
        }
        Ok(changes)
    }

    // ---------------------------------------------------------------
    // Scanning
    // ---------------------------------------------------------------

    /// Scan every adapter of `id` and of every router found below it
    /// (`tb_scan_switch()`, iteratively).
    async fn scan_below<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        let mut work = [0 as RouterId; R];
        let (mut head, mut len) = (0usize, 0usize);
        if R > 0 {
            work[0] = id;
            len = 1;
        }
        while head < len {
            let cur = work[head];
            head += 1;
            let Some(n) = self.topo.get(cur).map(|r| r.header.max_port_number) else {
                continue;
            };
            for p in 1..=n {
                let (c, new) = self.scan_port(hal, ctl, PortRef::new(cur, p)).await?;
                changes.add(c);
                if let Some(new) = new
                    && len < R
                {
                    work[len] = new;
                    len += 1;
                }
            }
        }
        Ok(changes)
    }

    async fn scan_port_and_below<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let (mut changes, new) = self.scan_port(hal, ctl, at).await?;
        if let Some(new) = new {
            changes.add(self.scan_below(hal, ctl, new).await?);
        }
        Ok(changes)
    }

    /// `tb_scan_port()` for one adapter: the router found below it, if
    /// any. Failures to enumerate are logged and skipped, as Linux does;
    /// only a vanished NHI is an error.
    async fn scan_port<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<(Changes, Option<RouterId>)>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let none = (Changes::default(), None);
        let r = self.router(at.router)?;
        if r.is_upstream(at.port) {
            return Ok(none);
        }
        let Some(port) = r.port(at.port).copied() else {
            return Ok(none);
        };
        // "DP adapter HPD set, queuing hotplug": the DP OUT becomes a
        // resource and DP tunnels are looked for once this event is done.
        if port.kind == AdapterType::DpOut && !port.disabled && port.cap_adap != 0 {
            let parent_route = r.route;
            let found = async {
                let p = crate::dp::DpPort::at(&self.topo, at)?;
                Ok::<_, Error>(p.hpd_is_active(hal, ctl).await? && !p.is_enabled(hal, ctl).await?)
            }
            .await;
            match found {
                Ok(true) => {
                    log!(
                        hal,
                        Debug,
                        "{}:{} DP adapter HPD set, queuing hotplug",
                        parent_route,
                        at.port
                    );
                    if let Some(p) = self.topo.port_mut(at) {
                        p.dp_resource = true;
                    }
                    self.dp_scan_found = true;
                }
                Ok(false) => {}
                Err(e) if is_gone(&e) => return Err(e),
                Err(e) => hw::ignore(
                    hal,
                    Wait::DpTunnel {
                        route: parent_route,
                        port: at.port,
                    },
                    Err::<(), _>(e),
                ),
            }
            return Ok(none);
        }
        if !port.is_lane() || port.disabled {
            return Ok(none);
        }
        // "Downstream switch is reachable through two ports. Only scan on
        // the primary port (link_nr == 0)."
        if port.dual.is_some() && port.link_nr != 0 {
            return Ok(none);
        }
        let parent_route = r.route;
        if !self.wait_for_port(hal, ctl, parent_route, &port).await? {
            return Ok(none);
        }
        if port.remote.is_some() {
            return Ok(none);
        }
        let Some(route) = parent_route.downstream(at.port) else {
            return Ok(none);
        };
        match self.enumerate(hal, ctl, at, route).await {
            Ok((c, id)) => Ok((c, Some(id))),
            Err(e) if is_gone(&e) => Err(e),
            Err(e) => {
                hw::ignore(hal, Wait::Enumerate { route }, Err::<(), _>(e));
                Ok(none)
            }
        }
    }

    /// Enumerate and configure the router at `route` below `at`, link it,
    /// and create its USB3 tunnel.
    async fn enumerate<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        route: Route,
    ) -> Result<(Changes, RouterId)>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        let router = self.alloc_router(hal, ctl, route, Some(at)).await?;
        let id = self.topo.insert(router).ok_or(Invalid::TopologyFull)?;
        let set_up = async {
            self.configure_router(hal, ctl, id).await?;
            self.add_router(hal, ctl, id).await
        }
        .await;
        if let Err(e) = set_up {
            self.topo.remove(id);
            return Err(e);
        }
        changes.added += 1;
        // tb_configure_link(): link both ends (and both lanes)
        let up = self.router(id)?.upstream();
        let up_ref = PortRef::new(id, up);
        let down_dual = self.topo.port(at).and_then(|p| p.dual);
        let up_dual = self.topo.port(up_ref).and_then(|p| p.dual);
        if let Some(p) = self.topo.port_mut(at) {
            p.remote = Some(up_ref);
        }
        if let Some(p) = self.topo.port_mut(up_ref) {
            p.remote = Some(at);
        }
        if let (Some(dd), Some(ud)) = (down_dual, up_dual) {
            if let Some(p) = self.topo.port_mut(PortRef::new(at.router, dd)) {
                p.remote = Some(PortRef::new(id, ud));
            }
            if let Some(p) = self.topo.port_mut(PortRef::new(id, ud)) {
                p.remote = Some(PortRef::new(at.router, dd));
            }
        }
        // "Enable lane bonding if the link is currently two single lane
        // links"; a link that cannot be bonded stays as it is.
        if self.router(id)?.link_width < 2 {
            match self.lane_bonding_enable(hal, ctl, id).await {
                Ok(()) | Err(Error::Unsupported(Unsupported::LaneBonding { .. })) => {}
                Err(e) => tolerate(
                    hal,
                    Wait::LinkWidth {
                        route,
                        port: up_ref.port,
                    },
                    Err(e),
                )?,
            }
        }
        let r = self.configure_link(hal, ctl, id, at).await;
        tolerate(hal, Wait::ConfigureLink { route }, r)?;
        // CLx is not enabled (see the README); "failed to enable TMU" is
        // only a warning.
        let r = self.enable_tmu(hal, ctl, id).await;
        tolerate(hal, Wait::Tmu { route }, r)?;
        self.configuration_valid(hal, ctl, id).await?;
        if self.hotplug_active {
            match self.tunnel_usb3(hal, ctl, id).await {
                Ok(true) => changes.tunnels_up += 1,
                Ok(false) => {}
                Err(e) if is_gone(&e) => return Err(e),
                Err(e) => hw::ignore(hal, Wait::Tunnel { route }, Err::<(), _>(e)),
            }
        }
        self.add_dp_resources(hal, ctl, id).await?;
        log!(
            hal,
            Info,
            "new device found at {}, vendor={:#x} device={:#x}",
            route,
            self.router(id)?.header.vendor_id,
            self.router(id)?.header.device_id
        );
        Ok((changes, id))
    }

    /// `tb_wait_for_port(port, false)`: poll the lane adapter's state
    /// while it is connecting; `false` for a disabled or unplugged
    /// adapter, or one that never comes up ("failed to reach state
    /// TB_PORT_UP. Ignoring port...").
    async fn wait_for_port<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: Route,
        port: &Port,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if port.cap_phy == 0 {
            log!(hal, Warn, "{}:{} does not have PHY", route, port.number);
            return Ok(false);
        }
        let mut w = hw::wait::Paced::start(
            hal,
            Wait::PortUp {
                route,
                port: port.number,
            },
            self.timeouts.port_up,
        );
        loop {
            let state = self.port_state(hal, ctl, route, port).await?;
            match state {
                PortState::Disabled | PortState::Unplugged => return Ok(w.ready(false)),
                s if s.is_up() => return Ok(w.ready(true)),
                s => {
                    if w.not_yet(u32::from(s.raw())).await.is_err() {
                        log!(
                            hal,
                            Warn,
                            "{}:{} failed to reach state TB_PORT_UP. Ignoring port...",
                            route,
                            port.number
                        );
                        return Ok(false);
                    }
                }
            }
        }
    }

    /// `tb_port_state()`: the state field of `LANE_ADP_CS_1`.
    async fn port_state<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: Route,
        port: &Port,
    ) -> Result<PortState>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut w = [0u32; 2];
        ctl.read(hal, route, Space::Port, port.number, port.cap_phy, &mut w)
            .await?;
        Ok(PortState::from_raw(
            LaneAdpCs1(w[1]).get(LaneAdpCs1::STATE) as u8
        ))
    }

    // ---------------------------------------------------------------
    // Router allocation and configuration (switch.c, usb4.c, cap.c)
    // ---------------------------------------------------------------

    fn router(&self, id: RouterId) -> Result<&Router<P>> {
        self.topo.get(id).ok_or_else(|| Invalid::Router(id).into())
    }

    fn router_mut(&mut self, id: RouterId) -> Result<&mut Router<P>> {
        self.topo
            .get_mut(id)
            .ok_or_else(|| Invalid::Router(id).into())
    }

    /// `tb_switch_alloc()`: unlock the parent's adapter, find the upstream
    /// adapter, read the header, check the depth, find the capabilities.
    async fn alloc_router<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: Route,
        below: Option<PortRef>,
    ) -> Result<Router<P>>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if let Some(at) = below {
            // tb_port_unlock() -> usb4_port_unlock(): clear ADP_CS_4.LCK
            let parent = self.router(at.router)?;
            if parent.is_usb4() && parent.port(at.port).is_some_and(Port::is_lane) {
                let proute = parent.route;
                let mut v = [0u32];
                ctl.read(hal, proute, Space::Port, at.port, ADP_CS_4, &mut v)
                    .await?;
                let w = AdpCs4(v[0]).without(AdpCs4::LCK);
                ctl.write(hal, proute, Space::Port, at.port, ADP_CS_4, &[w.raw()])
                    .await?;
            }
        }
        let upstream = ctl.upstream_port(hal, route).await?;
        let mut w = [0u32; ROUTER_HEADER_DWORDS];
        ctl.read(hal, route, Space::Switch, 0, 0, &mut w).await?;
        let read = RouterHeader::decode(w);
        let header = RouterHeader {
            upstream_port_number: upstream,
            depth: route.depth(),
            route: route.raw(),
            enabled: false,
            ..read
        };
        let root_usb4 = self
            .root
            .and_then(|r| self.topo.get(r))
            .is_some_and(Router::is_usb4);
        let max = if header.is_usb4() || root_usb4 {
            USB4_MAX_DEPTH
        } else {
            TB_MAX_DEPTH
        };
        if route.depth() > max {
            return Err(Unsupported::Depth(route.depth()).into());
        }
        let parent = below.map(|b| b.router);
        let mut router = Router::new(route, header, parent).ok_or(Unsupported::TooManyPorts {
            max: header.max_port_number,
        })?;
        router.caps = self
            .find_router_caps(hal, ctl, route, read.first_cap_offset)
            .await?;
        Ok(router)
    }

    /// Walk the router capability list once (`tb_switch_next_cap()`),
    /// recording what `tb_switch_alloc()` looks up with four
    /// `tb_switch_find_vse_cap()` walks.
    async fn find_router_caps<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: Route,
        first: u8,
    ) -> Result<crate::topology::RouterCaps>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut caps = crate::topology::RouterCaps::default();
        let mut offset = u16::from(first);
        let mut n = 0;
        while offset != 0 && n < MAX_CAPS {
            n += 1;
            let mut w = [0u32; 2];
            ctl.read(hal, route, Space::Switch, 0, offset, &mut w)
                .await?;
            let Some(c) = switch_next_cap(w) else {
                break;
            };
            match (c.id, c.vsec_id) {
                (switch_cap_id::TMU, _) => caps.tmu = offset,
                (switch_cap_id::VSE, vse_cap_id::PLUG_EVENTS) => caps.plug_events = offset,
                (switch_cap_id::VSE, vse_cap_id::TIME2) => caps.vsec_tmu = offset,
                (switch_cap_id::VSE, vse_cap_id::LINK_CONTROLLER) => caps.lc = offset,
                (switch_cap_id::VSE, vse_cap_id::CP_LP) => caps.lp = offset,
                _ => {}
            }
            offset = c.next;
        }
        Ok(caps)
    }

    /// `tb_switch_configure()`: write `ROUTER_CS_1..4` (enabled, the 255 ms
    /// notification timeout, the CM USB4 version), then
    /// `usb4_switch_setup()`; a pre-USB4 router needs its plug events
    /// capability and gets plug events turned on
    /// (`tb_plug_events_active()`).
    async fn configure_router<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        let route = r.route;
        let header = r.header.configured(r.header.upstream_port_number, route);
        let plug_events = r.caps.plug_events;
        if !header.is_usb4() && plug_events == 0 {
            log!(hal, Warn, "cannot find TB_VSE_CAP_PLUG_EVENTS aborting");
            return Err(Unsupported::NotUsb4 { route }.into());
        }
        let w = header.encode();
        ctl.write(hal, route, Space::Switch, 0, ROUTER_CS_1, &w[1..5])
            .await?;
        self.router_mut(id)?.header = header;
        if header.is_usb4() {
            self.usb4_setup(hal, ctl, id).await
        } else {
            self.plug_events_active(hal, ctl, id, true).await
        }
    }

    /// `usb4_switch_setup()` for a device router: decide USB3 and PCIe
    /// tunnelling (`UTO` if the link is USB4 and the parent has a USB3
    /// downstream adapter; `PTO` if the parent has a PCIe downstream
    /// adapter, with `HCO` if the router has an internal xHCI that USB3
    /// tunnelling does not replace), clear `CNS`, and wait for
    /// `ROUTER_CS_6.RR`.
    async fn usb4_setup<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        if r.route.is_root() {
            return Ok(());
        }
        let route = r.route;
        let mut v = [0u32];
        ctl.read(hal, route, Space::Switch, 0, ROUTER_CS_6, &mut v)
            .await?;
        let cs6 = RouterCs6(v[0]);
        let down = self.topo.downstream_port(id).ok_or(Invalid::Router(id))?;
        let link_usb4 = self.link_is_usb4(hal, ctl, down).await?;
        self.router_mut(id)?.link_usb4 = link_usb4;
        let mut xhci = cs6.is_set(RouterCs6::HCI);
        let parent = self.router(down.router)?;
        let parent_usb3 = parent.find_port(AdapterType::Usb3Down).is_some();
        let parent_pcie = parent.find_port(AdapterType::PcieDown).is_some();
        ctl.read(hal, route, Space::Switch, 0, ROUTER_CS_5, &mut v)
            .await?;
        let mut cs5 = RouterCs5(v[0]);
        if self.allowed.usb3 && link_usb4 && parent_usb3 {
            cs5 = cs5.with(RouterCs5::UTO, 1);
            xhci = false;
        }
        if self.allowed.pcie && parent_pcie {
            cs5 = cs5.with(RouterCs5::PTO, 1);
            if xhci {
                cs5 = cs5.with(RouterCs5::HCO, 1);
            }
        }
        // "TBT3 supported by the CM"
        cs5 = cs5.without(RouterCs5::CNS);
        ctl.write(hal, route, Space::Switch, 0, ROUTER_CS_5, &[cs5.raw()])
            .await?;
        self.router_bit(
            hal,
            ctl,
            route,
            ROUTER_CS_6,
            RouterCs6::RR.mask(),
            Wait::RouterReady { route },
        )
        .await
    }

    /// `link_is_usb4()`: the downstream adapter has a USB4 port
    /// capability and `PORT_CS_18.TCM` is clear.
    async fn link_is_usb4<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        down: PortRef,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(down.router)?;
        let route = r.route;
        let cap = r.port(down.port).map_or(0, |p| p.cap_usb4);
        if cap == 0 {
            return Ok(false);
        }
        let mut v = [0u32];
        ctl.read(hal, route, Space::Port, down.port, cap + PORT_CS_18, &mut v)
            .await?;
        Ok(!PortCs18(v[0]).is_set(PortCs18::TCM))
    }

    /// `tb_switch_wait_for_bit()`: poll a router register until `bits`
    /// are all set.
    async fn router_bit<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: Route,
        offset: u16,
        bits: u32,
        what: Wait,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut w = hw::wait::Paced::start(hal, what, self.timeouts.router_bit);
        loop {
            let mut v = [0u32];
            ctl.read(hal, route, Space::Switch, 0, offset, &mut v)
                .await?;
            if v[0] & bits == bits {
                w.ready(());
                return Ok(());
            }
            w.not_yet(v[0]).await?;
        }
    }

    /// `usb4_switch_configuration_valid()`: set `ROUTER_CS_5.CV` and wait
    /// for `ROUTER_CS_6.CR` (device USB4 routers only).
    async fn configuration_valid<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        if !r.is_usb4() || r.route.is_root() {
            return Ok(());
        }
        let route = r.route;
        let mut v = [0u32];
        ctl.read(hal, route, Space::Switch, 0, ROUTER_CS_5, &mut v)
            .await?;
        let cs5 = RouterCs5(v[0]).with(RouterCs5::CV, 1);
        ctl.write(hal, route, Space::Switch, 0, ROUTER_CS_5, &[cs5.raw()])
            .await?;
        self.router_bit(
            hal,
            ctl,
            route,
            ROUTER_CS_6,
            RouterCs6::CR.mask(),
            Wait::ConfigReady { route },
        )
        .await
    }

    /// A USB4 router operation (`usb4_native_switch_op()`): metadata and
    /// data in, the opcode with `OV`, wait for `OV` to clear, `ONS` is
    /// "not supported", then status, metadata and data out.
    #[allow(clippy::too_many_arguments)]
    pub async fn router_op<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: Route,
        op: RouterOp,
        metadata: Option<&mut u32>,
        tx: &[u32],
        rx: &mut [u32],
    ) -> Result<u8>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if tx.len() > USB4_DATA_DWORDS || rx.len() > USB4_DATA_DWORDS {
            return Err(Invalid::Length(tx.len().max(rx.len())).into());
        }
        let opcode = op as u16;
        if let Some(m) = &metadata {
            ctl.write(hal, route, Space::Switch, 0, ROUTER_CS_25, &[**m])
                .await?;
        }
        if !tx.is_empty() {
            ctl.write(hal, route, Space::Switch, 0, ROUTER_CS_9, tx)
                .await?;
        }
        let start = RouterCs26(0)
            .with(RouterCs26::OPCODE, u32::from(opcode))
            .with(RouterCs26::OV, 1);
        ctl.write(hal, route, Space::Switch, 0, ROUTER_CS_26, &[start.raw()])
            .await?;
        let mut w = hw::wait::Paced::start(
            hal,
            Wait::RouterOp { route, opcode },
            self.timeouts.router_op,
        );
        let mut v = [0u32];
        loop {
            ctl.read(hal, route, Space::Switch, 0, ROUTER_CS_26, &mut v)
                .await?;
            if !RouterCs26(v[0]).is_set(RouterCs26::OV) {
                w.ready(());
                break;
            }
            w.not_yet(v[0]).await?;
        }
        let cs26 = RouterCs26(v[0]);
        if cs26.is_set(RouterCs26::ONS) {
            return Err(Unsupported::RouterOp { route, opcode }.into());
        }
        if let Some(m) = metadata {
            let mut mv = [0u32];
            ctl.read(hal, route, Space::Switch, 0, ROUTER_CS_25, &mut mv)
                .await?;
            *m = mv[0];
        }
        if !rx.is_empty() {
            ctl.read(hal, route, Space::Switch, 0, ROUTER_CS_9, rx)
                .await?;
        }
        Ok(cs26.get(RouterCs26::STATUS) as u8)
    }

    /// `usb4_switch_credits_init()`: the buffer allocation operation,
    /// validated. Linux runs it before the adapters are read, so the
    /// validation sees none of them (only the host router's `baMaxHI` is
    /// checked); that is kept.
    async fn credits_init<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<Credits>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        let route = r.route;
        let mut facts = RouterFacts {
            host: route.is_root(),
            ..RouterFacts::default()
        };
        for p in r.ports() {
            match p.kind {
                AdapterType::Lane => facts.lane_adapters += 1,
                AdapterType::DpIn => facts.dp_in = true,
                AdapterType::DpOut => facts.dp_out = true,
                AdapterType::Usb3Down | AdapterType::Usb3Up => facts.usb3 = true,
                AdapterType::PcieDown | AdapterType::PcieUp => facts.pcie = true,
                _ => {}
            }
        }
        let mut metadata = 0u32;
        let mut data = [0u32; USB4_DATA_DWORDS];
        let status = self
            .router_op(
                hal,
                ctl,
                route,
                RouterOp::BufferAlloc,
                Some(&mut metadata),
                &[],
                &mut data,
            )
            .await?;
        if status != 0 {
            return Err(Fault::RouterOp {
                route,
                opcode: RouterOp::BufferAlloc as u16,
                status,
            }
            .into());
        }
        let ba = BufferAlloc::parse(metadata, &data).ok_or(Invalid::Length(16))?;
        if !ba.valid_for(&facts) {
            return Err(Invalid::Length(0).into());
        }
        Ok(Credits::from_alloc(&ba))
    }

    /// `tb_switch_add()` minus the device model: the buffer allocation
    /// ("using defaults" if it fails), every adapter (`tb_init_port()`),
    /// dual links, the upstream link's speed and width and bonding, and
    /// hot plug enabled on every USB4 port.
    async fn add_router<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        let route = r.route;
        let usb4 = r.is_usb4();
        let max = r.header.max_port_number;
        if usb4 {
            match self.credits_init(hal, ctl, id).await {
                Ok(c) => self.router_mut(id)?.credits = c,
                Err(e) if is_gone(&e) => return Err(e),
                Err(e) => {
                    log!(
                        hal,
                        Info,
                        "failed to determine preferred buffer allocation, using defaults"
                    );
                    hw::ignore(hal, Wait::Credits { route }, Err::<(), _>(e));
                }
            }
        }
        for n in 1..=max {
            let port = self.init_port(hal, ctl, route, n).await?;
            *self
                .router_mut(id)?
                .port_mut(n)
                .ok_or(Invalid::Router(id))? = port;
        }
        self.router_mut(id)?.link_dual_ports();
        if !route.is_root() {
            self.link_init(hal, ctl, id).await?;
        }
        tmu::init(hal, ctl, &mut self.topo, id).await?;
        // tb_switch_port_hotplug_enable(): usb4_port_hotplug_enable()
        for n in 1..=max {
            if self.router(id)?.port(n).is_some_and(|p| p.cap_usb4 != 0) {
                let mut v = [0u32];
                ctl.read(hal, route, Space::Port, n, ADP_CS_5, &mut v)
                    .await?;
                let w = AdpCs5(v[0]).without(AdpCs5::DHP);
                ctl.write(hal, route, Space::Port, n, ADP_CS_5, &[w.raw()])
                    .await?;
            }
        }
        Ok(())
    }

    /// `tb_init_port()`: the header (an adapter without configuration
    /// space is disabled), then the capabilities: PHY and USB4 port for a
    /// lane adapter (and the control path's credits from its HopID 0
    /// entry, 2 if unknown), the adapter capability otherwise.
    async fn init_port<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: Route,
        n: u8,
    ) -> Result<Port>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut w = [0u32; ADAPTER_HEADER_DWORDS];
        match ctl.read(hal, route, Space::Port, n, 0, &mut w).await {
            Ok(_) => {}
            Err(e) if is_no_config_space(&e) => {
                log!(hal, Debug, "port {} not implemented", n);
                return Ok(Port::empty(n));
            }
            Err(e) => return Err(e),
        }
        let header = AdapterHeader::decode(w);
        let mut port = Port::from_header(n, header);
        let first = header.first_cap_offset;
        if port.is_lane() {
            port.cap_phy = self
                .find_port_cap(hal, ctl, route, n, first, port_cap_id::PHY)
                .await?;
            if port.cap_phy == 0 {
                log!(hal, Warn, "{}:{} non switch port without a PHY", route, n);
            }
            port.cap_usb4 = self
                .find_port_cap(hal, ctl, route, n, first, port_cap_id::USB4)
                .await?;
            if port.cap_usb4 != 0 {
                let mut h = [0u32; HOP_DWORDS];
                if ctl
                    .read(hal, route, Space::Hops, n, 0, &mut h)
                    .await
                    .is_ok()
                {
                    port.ctl_credits = u16::from(Hop::decode(h).initial_credits);
                }
            }
            if port.ctl_credits == 0 {
                port.ctl_credits = 2;
            }
            // tb_switch_tmu_init(): TB_PORT_CAP_TIME1 (looked up on lane
            // adapters only, the only ones the TMU code touches).
            port.cap_tmu = self
                .find_port_cap(hal, ctl, route, n, first, port_cap_id::TIME1)
                .await?;
        } else {
            port.cap_adap = self
                .find_port_cap(hal, ctl, route, n, first, port_cap_id::ADAP)
                .await?;
        }
        Ok(port)
    }

    /// `tb_port_find_cap()`: walk the adapter capability list for `id`;
    /// 0 if absent.
    async fn find_port_cap<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: Route,
        n: u8,
        first: u8,
        id: u8,
    ) -> Result<u16>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut offset = u16::from(first);
        let mut k = 0;
        while offset != 0 && k < MAX_CAPS {
            k += 1;
            let mut w = [0u32];
            ctl.read(hal, route, Space::Port, n, offset, &mut w).await?;
            let (next, cap) = port_cap(w[0]);
            if cap == id {
                return Ok(offset);
            }
            offset = u16::from(next);
        }
        Ok(0)
    }

    /// `tb_switch_update_link_attributes()` + `tb_switch_link_init()`: the
    /// upstream link's speed and width, and both ends marked bonded when
    /// it is two lanes wide, with their credits re-read
    /// (`tb_port_update_credits()`).
    async fn link_init<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>, id: RouterId) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        let route = r.route;
        let up = r.upstream();
        let Some(cap) = r.port(up).map(|p| p.cap_phy).filter(|c| *c != 0) else {
            return Ok(());
        };
        let mut v = [0u32];
        ctl.read(hal, route, Space::Port, up, cap + LANE_ADP_CS_1, &mut v)
            .await?;
        let cs1 = LaneAdpCs1(v[0]);
        let speed = match cs1.get(LaneAdpCs1::CURRENT_SPEED) {
            LANE_SPEED_GEN4 => 40,
            LANE_SPEED_GEN3 => 20,
            _ => 10,
        };
        // tb_port_get_link_width(): the current width field (1 single, 2 dual).
        let width = if cs1.get(LaneAdpCs1::CURRENT_WIDTH) >= 2 {
            2
        } else {
            1
        };
        let bonded = width >= 2;
        let down = self.topo.downstream_port(id).ok_or(Invalid::Router(id))?;
        {
            let r = self.router_mut(id)?;
            r.link_speed = speed;
            r.link_width = width;
        }
        for end in [PortRef::new(id, up), down] {
            let dual = self.topo.port(end).and_then(|p| p.dual);
            for p in [Some(end.port), dual].into_iter().flatten() {
                if let Some(port) = self.topo.port_mut(PortRef::new(end.router, p)) {
                    port.bonded = bonded;
                }
            }
            let eroute = self.router(end.router)?.route;
            let mut c = [0u32];
            ctl.read(hal, eroute, Space::Port, end.port, ADP_CS_4, &mut c)
                .await?;
            if let Some(port) = self.topo.port_mut(end) {
                port.header.nfc_credits = c[0];
                port.total_credits = AdpCs4(c[0]).get(AdpCs4::TOTAL_BUFFERS) as u16;
            }
        }
        Ok(())
    }

    /// `tb_switch_configure_link()`: the router's upstream adapter, then
    /// the parent's downstream adapter, set configured: `PORT_CS_19.PC` on
    /// a USB4 router, `TB_LC_SX_CTRL` through the link controller on a
    /// Thunderbolt 2/3 one.
    async fn configure_link<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
        down: PortRef,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let up = PortRef::new(id, self.router(id)?.upstream());
        for p in [up, down] {
            self.set_port_configured(hal, ctl, p, true).await?;
        }
        Ok(())
    }

    /// `tb_port_reset()`: `usb4_port_reset()` (`PORT_CS_19.DPR` set, 10 ms,
    /// cleared), or the link controller's `tb_lc_reset_port()`.
    async fn port_reset<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>, at: PortRef) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(at.router)?;
        if !r.is_usb4() {
            // tb_port_reset() -> tb_lc_reset_port()
            let lc = crate::lc::Lc::of(r);
            return lc
                .reset_port(hal, ctl, at.port, self.timeouts.port_reset)
                .await;
        }
        let route = r.route;
        let cap = r.port(at.port).map_or(0, |p| p.cap_usb4);
        if cap == 0 {
            return Ok(());
        }
        let mut v = [0u32];
        ctl.read(hal, route, Space::Port, at.port, cap + PORT_CS_19, &mut v)
            .await?;
        let set = PortCs19(v[0]).with(PortCs19::DPR, 1);
        ctl.write(
            hal,
            route,
            Space::Port,
            at.port,
            cap + PORT_CS_19,
            &[set.raw()],
        )
        .await?;
        hal.sleep(self.timeouts.port_reset).await;
        ctl.read(hal, route, Space::Port, at.port, cap + PORT_CS_19, &mut v)
            .await?;
        let clear = PortCs19(v[0]).without(PortCs19::DPR);
        ctl.write(
            hal,
            route,
            Space::Port,
            at.port,
            cap + PORT_CS_19,
            &[clear.raw()],
        )
        .await
    }

    /// `tb_switch_reset_host()` for a USB4 host router: downstream port
    /// reset of every lane adapter with a USB4 port, protocol adapters
    /// disabled, and the path entries of each cleared from HopID 8 to its
    /// maximum input HopID.
    async fn reset_host<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let route = self.router(id)?.route;
        let max = self.router(id)?.header.max_port_number;
        for n in 1..=max {
            let port = *self.router(id)?.port(n).ok_or(Invalid::Router(id))?;
            if port.disabled {
                continue;
            }
            let at = PortRef::new(id, n);
            match port.kind {
                AdapterType::Lane => {
                    self.port_reset(hal, ctl, at).await?;
                    // "USB4 Lane 1 adapters do not have accessible path config space."
                    if port.cap_usb4 == 0 {
                        continue;
                    }
                }
                AdapterType::Usb3Down | AdapterType::Usb3Up => {
                    let r = tunnel::usb3_port_enable(hal, ctl, &self.topo, at, false).await;
                    tolerate(hal, Wait::ClearPath { port: n }, r)?;
                }
                AdapterType::PcieDown | AdapterType::PcieUp => {
                    let r = tunnel::pci_port_enable(hal, ctl, &self.topo, at, false).await;
                    tolerate(hal, Wait::ClearPath { port: n }, r)?;
                }
                AdapterType::DpIn | AdapterType::DpOut => {
                    // tb_dp_port_enable(port, false): clear ADP_DP_CS_0.VE/AE.
                    if port.cap_adap != 0 {
                        let mut v = [0u32];
                        ctl.read(hal, route, Space::Port, n, port.cap_adap, &mut v)
                            .await?;
                        let w = v[0] & !(3 << 30);
                        ctl.write(hal, route, Space::Port, n, port.cap_adap, &[w])
                            .await?;
                    }
                }
                _ => continue,
            }
            let lane_or_legacy = port.is_lane() || !self.router(id)?.is_usb4();
            for hop in TB_PATH_MIN_HOPID..=port.header.max_in_hop_id {
                deactivate_hop(
                    hal,
                    ctl,
                    &self.timeouts,
                    route,
                    n,
                    hop,
                    true,
                    lane_or_legacy,
                )
                .await?;
            }
        }
        Ok(())
    }

    // ---------------------------------------------------------------
    // Tunnels
    // ---------------------------------------------------------------

    fn store(&mut self, t: &Tunnel) -> Result<()> {
        let slot = self
            .tunnels
            .iter_mut()
            .find(|s| s.is_none())
            .ok_or(Invalid::TunnelsFull)?;
        *slot = Some(*t);
        Ok(())
    }

    /// `tb_create_usb3_tunnels()`: a USB3 tunnel to every router below
    /// `id` that has none yet.
    async fn create_usb3_tunnels<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        let mut sub = [0 as RouterId; R];
        let n = self.topo.subtree(id, &mut sub);
        for child in &sub[..n] {
            if *child == id {
                continue;
            }
            match self.tunnel_usb3(hal, ctl, *child).await {
                Ok(true) => changes.tunnels_up += 1,
                Ok(false) => {}
                Err(e) if is_gone(&e) => return Err(e),
                Err(e) => {
                    let route = self.router(*child)?.route;
                    hw::ignore(hal, Wait::Tunnel { route }, Err::<(), _>(e));
                }
            }
        }
        Ok(changes)
    }

    /// `tb_tunnel_usb3()`: a USB3 tunnel from the parent's USB3 downstream
    /// adapter mapped to the router's USB4 port to the router's USB3
    /// upstream adapter, if allowed, the link is USB4, the parent's own
    /// USB3 upstream adapter is enabled, and none exists. From the host,
    /// the isochronous allocation is what the links have available, at
    /// most 90 % of the adapters' link rate; deeper, the first-hop
    /// tunnel's unused bandwidth is released around the setup and taken
    /// back after.
    /// Returns whether a tunnel went up.
    async fn tunnel_usb3<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if !self.allowed.usb3 {
            return Ok(false);
        }
        let r = self.router(id)?;
        let Some(up) = r.find_port(AdapterType::Usb3Up) else {
            return Ok(false);
        };
        if !r.link_usb4 {
            return Ok(false);
        }
        let up = PortRef::new(id, up);
        if self.tunnels().any(|t| t.kind == Kind::Usb3 && t.dst == up) {
            return Ok(false);
        }
        let at = self.topo.downstream_port(id).ok_or(Invalid::Router(id))?;
        let parent = self.router(at.router)?;
        let idx = parent.usb4_port_index(at.port);
        let Some(down) = parent.nth_port(AdapterType::Usb3Down, idx) else {
            return Ok(false);
        };
        let down = PortRef::new(at.router, down);
        if self.usb3_enabled(hal, ctl, down).await? {
            return Ok(false);
        }
        let parent_root = self.router(at.router)?.route.is_root();
        if !parent_root {
            let Some(pu) = self.router(at.router)?.find_port(AdapterType::Usb3Up) else {
                return Ok(false);
            };
            if !self
                .usb3_enabled(hal, ctl, PortRef::new(at.router, pu))
                .await?
            {
                return Ok(false);
            }
        }
        if !parent_root {
            // "Make all unused bandwidth available for the new tunnel"
            self.release_unused_usb3(hal, ctl, down, up).await?;
        }
        let r = async {
            let (au, ad) = self.available_bandwidth(hal, ctl, down, up).await?;
            if au < 1500 || ad < 1500 {
                log!(
                    hal,
                    Info,
                    "less than 1.5 Gb/s available for USB3 at {}",
                    self.router(id)?.route
                );
            }
            let bandwidth = if parent_root {
                let rate = if au > 0 || ad > 0 {
                    tunnel::usb3_max_rate(hal, ctl, &self.topo, up, down).await?
                } else {
                    0
                };
                Some((rate.min(au), rate.min(ad)))
            } else {
                None
            };
            let mut t = Tunnel::alloc_usb3(&mut self.topo, up, down, bandwidth)?;
            if let Err(e) = tunnel::activate(hal, ctl, &self.timeouts, &mut self.topo, &mut t).await
            {
                log!(hal, Info, "USB3 tunnel activation failed, aborting");
                t.free(&mut self.topo);
                return Err(e);
            }
            if let Err(e) = self.store(&t) {
                t.free(&mut self.topo);
                return Err(e);
            }
            Ok(())
        }
        .await;
        if !parent_root {
            let c = self.reclaim_usb3(hal, ctl, down, up).await;
            if matches!(c, Err(Error::Gone)) {
                return Err(Error::Gone);
            }
        }
        r.map(|()| true)
    }

    async fn usb3_enabled<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        p: PortRef,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(p.router)?;
        let route = r.route;
        let cap = r.port(p.port).map_or(0, |x| x.cap_adap);
        if cap == 0 {
            return Ok(false);
        }
        let mut v = [0u32];
        ctl.read(
            hal,
            route,
            Space::Port,
            p.port,
            cap + crate::wire::config::ADP_USB3_CS_0,
            &mut v,
        )
        .await?;
        Ok(crate::wire::config::AdpUsb3Cs0(v[0]).is_set(crate::wire::config::AdpUsb3Cs0::PE))
    }

    /// Approve router `id` (`tb_tunnel_pci()`, the software CM's
    /// `approve_switch`): a PCIe tunnel from the parent's PCIe downstream
    /// adapter (the one mapped to the router's USB4 port if unused, else
    /// the first unused) to the router's PCIe upstream adapter. A router
    /// with no PCIe upstream adapter is approved with no tunnel. After the
    /// tunnel a Titan Ridge directly below the host enables PCIe L1, and a
    /// Thunderbolt 3 router connects its internal xHCI.
    pub async fn authorize<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.authorize_inner(hal, ctl, id).await;
        r.map_err(|e| self.fail(hal, e))
    }

    async fn authorize_inner<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        let r = self.router(id)?;
        if r.authorized {
            return Ok(changes);
        }
        let Some(up) = r.find_port(AdapterType::PcieUp) else {
            self.router_mut(id)?.authorized = true;
            return Ok(changes);
        };
        let up = PortRef::new(id, up);
        let at = self.topo.downstream_port(id).ok_or(Invalid::Router(id))?;
        let Some(down) = self.find_pcie_down(hal, ctl, at).await? else {
            self.router_mut(id)?.authorized = true;
            return Ok(changes);
        };
        let mut t = Tunnel::alloc_pci(&mut self.topo, self.allowed, up, down)?;
        if let Err(e) = tunnel::activate(hal, ctl, &self.timeouts, &mut self.topo, &mut t).await {
            log!(hal, Info, "PCIe tunnel activation failed, aborting");
            t.free(&mut self.topo);
            return Err(e);
        }
        if let Err(e) = self.store(&t) {
            t.free(&mut self.topo);
            return Err(e);
        }
        // "PCIe L1 is needed to enable CL0s for Titan Ridge"; then the
        // internal xHCI. Both only warnings.
        let route = self.router(id)?.route;
        let r = self.pcie_l1_enable(hal, ctl, id).await;
        tolerate(hal, Wait::Xhci { route }, r)?;
        let r = self.xhci_connect(hal, ctl, id, true).await;
        tolerate(hal, Wait::Xhci { route }, r)?;
        self.router_mut(id)?.authorized = true;
        changes.tunnels_up = 1;
        Ok(changes)
    }

    /// `tb_find_pcie_down()`: on a USB4 router the PCIe downstream adapter
    /// mapped to the USB4 port (`usb4_switch_map_pcie_down()`), on a
    /// Thunderbolt 1-3 host router the one Linux hard-codes per controller
    /// family, if it is not already enabled; otherwise the first unused one
    /// (`tb_find_unused_port()`).
    async fn find_pcie_down<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<Option<PortRef>>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let parent = self.router(at.router)?;
        let mapped = if parent.is_usb4() {
            let idx = parent.usb4_port_index(at.port);
            parent.nth_port(AdapterType::PcieDown, idx)
        } else if parent.route.is_root() {
            // "Hard-coded Thunderbolt port to PCIe down port mapping per
            // controller"
            use crate::wire::lc::{Family, family, phy_port};
            let first = phy_port(at.port) == 0;
            let index = match family(parent.header.vendor_id, parent.header.device_id) {
                Family::CactusRidge | Family::AlpineRidge => Some(if first { 6 } else { 7 }),
                Family::FalconRidge => Some(if first { 6 } else { 8 }),
                Family::TitanRidge => Some(if first { 8 } else { 9 }),
                Family::Other => None,
            };
            index.filter(|i| {
                parent
                    .port(*i)
                    .is_some_and(|p| p.kind == AdapterType::PcieDown)
            })
        } else {
            None
        };
        if let Some(d) = mapped {
            let d = PortRef::new(at.router, d);
            if !tunnel::pci_port_is_enabled(hal, ctl, &self.topo, d).await? {
                return Ok(Some(d));
            }
        }
        let n = self.router(at.router)?.header.max_port_number;
        for p in 1..=n {
            let r = self.router(at.router)?;
            let port = r.port(p).ok_or(Invalid::Router(at.router))?;
            if r.is_upstream(p) || port.kind != AdapterType::PcieDown || port.cap_adap == 0 {
                continue;
            }
            let d = PortRef::new(at.router, p);
            if !tunnel::pci_port_is_enabled(hal, ctl, &self.topo, d).await? {
                return Ok(Some(d));
            }
        }
        Ok(None)
    }

    /// Withdraw approval of router `id` (`tb_disconnect_pci()`): a
    /// Thunderbolt 3 router's internal xHCI disconnected, its PCIe tunnel
    /// down and freed.
    pub async fn deauthorize<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        let r = self.router(id)?;
        let Some(up) = r.find_port(AdapterType::PcieUp) else {
            return Ok(changes);
        };
        let up = PortRef::new(id, up);
        let Some(i) =
            (0..T).find(|i| self.tunnels[*i].is_some_and(|t| t.kind == Kind::Pcie && t.dst == up))
        else {
            return Ok(changes);
        };
        let Some(mut t) = self.tunnels[i] else {
            return Ok(changes);
        };
        self.xhci_connect(hal, ctl, id, false)
            .await
            .map_err(|e| self.fail(hal, e))?;
        let r = tunnel::deactivate(hal, ctl, &self.timeouts, &mut self.topo, &mut t).await;
        t.free(&mut self.topo);
        self.tunnels[i] = None;
        self.router_mut(id)?.authorized = false;
        changes.tunnels_down = 1;
        r.map_err(|e| self.fail(hal, e))?;
        Ok(changes)
    }
}
