//! DisplayPort in the connection manager (Linux `tb.c`): the DP
//! resources (DP IN adapters whose router has a free DP resource, DP OUT
//! adapters with a monitor), pairing them into tunnels, the link bandwidth
//! accounting the tunnels need (with the USB3 tunnel giving back what it
//! does not use), the DPRX wait, bandwidth groups and the DPTX bandwidth
//! requests of USB4 bandwidth allocation mode.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Domain::tunnel_dp`] | `tb_tunnel_dp()`, `tb_tunnel_one_dp()`, `tb_find_dp_out()` |
//! | `add_dp_resources`, `dp_resource_available`/`_unavailable` | `tb_add_dp_resources()`, `tb_dp_resource_available()`, `tb_dp_resource_unavailable()` |
//! | `query_dp_resource`, `alloc_dp_resource` | `tb_switch_query_dp_resource()`, `tb_switch_alloc_dp_resource()`, `tb_switch_dealloc_dp_resource()` |
//! | `available_bandwidth` | `tb_available_bandwidth()`, `tb_maximum_bandwidth()`, `tb_consumed_usb3_pcie_bandwidth()`, `tb_consumed_dp_bandwidth()` |
//! | `release_unused_usb3`, `reclaim_usb3` | `tb_release_unused_usb3_bandwidth()`, `tb_reclaim_usb3_bandwidth()` |
//! | `poll_dprx` | `tb_dp_dprx_work()`, `tb_dp_tunnel_active()` |
//! | `dp_bandwidth_request` | `tb_handle_dp_bandwidth_request()`, `tb_alloc_dp_bandwidth()` |
//! | `recalc_estimated` | `tb_recalc_estimated_bandwidth()` |
//!
//! Deviations: the resource list is the adapters' `dp_resource` flags,
//! walked device routers first (in topology order), then the host router,
//! where Linux puts the newest device's DP IN first; bandwidth released by
//! a lowered allocation goes back at once (Linux holds it for the group
//! for 10 s); links are only symmetric (no asymmetric Gen 4 links), and
//! no PCIe bandwidth is reserved (USB4 v2 Gen 4 only).

use hw::{DmaBuffer, Hal, Mmio, log};

use super::{Changes, Domain, is_gone};
use crate::ctl::Ctl;
use crate::dp::DpPort;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::lc::Lc;
use crate::path::tolerate;
use crate::topology::{PortRef, RouterId};
use crate::tunnel::{self, Dprx, Kind, Tunnel, direction_downstream};
use crate::wire::config::{AdapterType, LANE_ADP_CS_1, LaneAdpCs1, link_speed};
use crate::wire::ctl::Space;
use crate::wire::dp::{MAX_GROUPS, link_bandwidth, usb3_consumed};
use crate::wire::usb4::RouterOp;

/// Largest bandwidth an asymmetric Gen 4 link carries: where
/// `tb_available_bandwidth()` starts its minimum.
const MAX_LINK_BW: u32 = 120_000;

impl<const R: usize, const P: usize, const T: usize> Domain<R, P, T> {
    // ---------------------------------------------------------------
    // DP resources
    // ---------------------------------------------------------------

    /// A USB4 DP resource router operation on DP IN `at`: `Ok(None)` if
    /// the router does not support it (`-EOPNOTSUPP`), else the status.
    async fn dp_resource_op<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        op: RouterOp,
    ) -> Result<Option<u8>>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let route = self.router(at.router)?.route;
        let mut metadata = u32::from(at.port);
        match self
            .router_op(hal, ctl, route, op, Some(&mut metadata), &[], &mut [])
            .await
        {
            Ok(status) => Ok(Some(status)),
            Err(Error::Unsupported(crate::error::Unsupported::RouterOp { .. })) => Ok(None),
            Err(e) => Err(e),
        }
    }

    /// `tb_switch_query_dp_resource()`: the router operation on USB4 (not
    /// supported: available), the link controller's sink allocation
    /// otherwise. A failure is "not available".
    async fn query_dp_resource<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(at.router)?;
        if r.is_usb4() {
            return match self
                .dp_resource_op(hal, ctl, at, RouterOp::QueryDpResource)
                .await
            {
                Ok(None) => Ok(true),
                Ok(Some(s)) => Ok(s == 0),
                Err(Error::Gone) => Err(Error::Gone),
                Err(_) => Ok(false),
            };
        }
        let lc = Lc::of(r);
        let r = *r;
        lc.dp_sink_query(hal, ctl, &r, at.port).await
    }

    /// `tb_switch_alloc_dp_resource()` (`alloc`) or
    /// `tb_switch_dealloc_dp_resource()`.
    async fn alloc_dp_resource<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        alloc: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(at.router)?;
        let route = r.route;
        if r.is_usb4() {
            let op = if alloc {
                RouterOp::AllocDpResource
            } else {
                RouterOp::DeallocDpResource
            };
            return match self.dp_resource_op(hal, ctl, at, op).await? {
                None | Some(0) => Ok(()),
                Some(_) => Err(Fault::DpResourceBusy {
                    route,
                    port: at.port,
                }
                .into()),
            };
        }
        let lc = Lc::of(r);
        let r = *r;
        lc.dp_sink(hal, ctl, &r, at.port, alloc).await
    }

    /// `tb_add_dp_resources()`: every DP IN of router `id` whose resource
    /// is available becomes a DP resource.
    pub(super) async fn add_dp_resources<H, M, D>(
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
        let n = self.router(id)?.header.max_port_number;
        for p in 1..=n {
            let r = self.router(id)?;
            let Some(port) = r.port(p) else { continue };
            if port.kind != AdapterType::DpIn || port.disabled || port.cap_adap == 0 {
                continue;
            }
            let at = PortRef::new(id, p);
            if self.query_dp_resource(hal, ctl, at).await? {
                if let Some(port) = self.topo.port_mut(at) {
                    port.dp_resource = true;
                }
                log!(
                    hal,
                    Debug,
                    "{}:{} DP IN resource available",
                    r_route(self, id),
                    p
                );
            }
        }
        Ok(())
    }

    /// Is DP adapter `at` enabled (`tb_port_is_enabled()`; a failed read
    /// is "no")?
    async fn dp_enabled<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let Ok(p) = DpPort::at(&self.topo, at) else {
            return Ok(false);
        };
        match p.is_enabled(hal, ctl).await {
            Ok(e) => Ok(e),
            Err(Error::Gone) => Err(Error::Gone),
            Err(_) => Ok(false),
        }
    }

    /// A DP adapter reported a plug (`tb_dp_resource_available()`): unless
    /// enabled or already a resource it becomes one, and DP tunnels are
    /// looked for.
    pub(super) async fn dp_resource_available<H, M, D>(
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
        if self.dp_enabled(hal, ctl, at).await? {
            return Ok(Changes::default());
        }
        let Some(port) = self.topo.port_mut(at) else {
            return Ok(Changes::default());
        };
        if port.dp_resource {
            return Ok(Changes::default());
        }
        port.dp_resource = true;
        self.tunnel_dp(hal, ctl).await
    }

    /// A DP adapter went away or its DPRX read failed
    /// (`tb_dp_resource_unavailable()`): its tunnel torn down, it stops
    /// being a resource, estimates recomputed, and another pairing tried.
    pub(super) async fn dp_resource_unavailable<H, M, D>(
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
        let mut changes = Changes::default();
        let found = (0..T).find(|i| {
            self.tunnels[*i].is_some_and(|t| t.kind == Kind::Dp && (t.src == at || t.dst == at))
        });
        if let Some(i) = found {
            self.deactivate_and_free(hal, ctl, i).await?;
            changes.tunnels_down += 1;
        }
        if let Some(port) = self.topo.port_mut(at) {
            port.dp_resource = false;
        }
        self.recalc_estimated(hal, ctl).await?;
        changes.add(self.tunnel_dp(hal, ctl).await?);
        Ok(changes)
    }

    /// `tb_disconnect_and_release_dp()`: every DP tunnel down, no DP
    /// resources left. Returns how many tunnels.
    pub(super) async fn disconnect_and_release_dp<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
    ) -> Result<u8>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut n = 0;
        for i in (0..T).rev() {
            if self.tunnels[i].is_some_and(|t| t.kind == Kind::Dp) {
                self.deactivate_and_free(hal, ctl, i).await?;
                n += 1;
            }
        }
        for id in 0..R as RouterId {
            if let Some(r) = self.topo.get_mut(id) {
                for p in r.ports_mut() {
                    p.dp_resource = false;
                }
            }
        }
        Ok(n)
    }

    /// The DP resources of `kind`, device routers first.
    fn dp_resources(&self, kind: AdapterType, out: &mut [PortRef]) -> usize {
        let mut n = 0;
        for pass in [false, true] {
            for (id, r) in self.topo.iter() {
                if r.route.is_root() != pass || r.unplugged {
                    continue;
                }
                for p in r.ports() {
                    if p.dp_resource && p.kind == kind && n < out.len() {
                        out[n] = PortRef::new(id, p.number);
                        n += 1;
                    }
                }
            }
        }
        n
    }

    // ---------------------------------------------------------------
    // Tunnels
    // ---------------------------------------------------------------

    /// Pair every free DP IN with a free DP OUT and tunnel between them
    /// (`tb_tunnel_dp()`): what the connection manager does whenever a
    /// DisplayPort resource appears or bandwidth frees up, and what a
    /// caller may ask for at any time. Nothing if the platform forbids DP
    /// tunnelling. A DP OUT pairs with a DP IN on another router; one on a
    /// device router only with a DP IN below the same host router
    /// downstream port. Failures to set up one tunnel are what Linux logs
    /// and skips; a vanished NHI is returned.
    pub async fn tunnel_dp<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        if !self.allowed.dp {
            return Ok(changes);
        }
        let mut ins = [PortRef::new(0, 0); 16];
        let n = self.dp_resources(AdapterType::DpIn, &mut ins);
        for &input in &ins[..n] {
            if self.dp_enabled(hal, ctl, input).await? {
                continue;
            }
            let Some(output) = self.find_dp_out(hal, ctl, input).await? else {
                continue;
            };
            match self.tunnel_one_dp(hal, ctl, input, output).await {
                Ok(c) => changes.add(c),
                Err(e) if is_gone(&e) => return Err(e),
                Err(e) => {
                    let route = r_route(self, input.router);
                    hw::ignore(
                        hal,
                        Wait::DpTunnel {
                            route,
                            port: input.port,
                        },
                        Err::<(), _>(e),
                    );
                }
            }
        }
        Ok(changes)
    }

    /// `tb_find_dp_out()`.
    async fn find_dp_out<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        input: PortRef,
    ) -> Result<Option<PortRef>>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let in_route = r_route(self, input.router);
        let host_port = (!in_route.is_root()).then(|| in_route.port_at(0));
        let mut outs = [PortRef::new(0, 0); 16];
        let n = self.dp_resources(AdapterType::DpOut, &mut outs);
        for &out in &outs[..n] {
            if self.dp_enabled(hal, ctl, out).await? {
                continue;
            }
            if out.router == input.router {
                continue;
            }
            let out_route = r_route(self, out.router);
            if let Some(hp) = host_port
                && !out_route.is_root()
                && out_route.port_at(0) != hp
            {
                continue;
            }
            return Ok(Some(out));
        }
        Ok(None)
    }

    /// The bandwidth group for a new tunnel from `input` to `output`
    /// (`tb_attach_bandwidth_group()`): that of a DP tunnel between the
    /// same two routers, else the lowest group no DP IN uses.
    fn attach_group(&mut self, input: PortRef, output: PortRef) -> Result<u8> {
        let shared = self
            .tunnels()
            .filter(|t| t.kind == Kind::Dp)
            .filter(|t| t.src.router == input.router && t.dst.router == output.router)
            .find_map(|t| self.topo.port(t.src).map(|p| p.group).filter(|g| *g != 0));
        let group = if let Some(g) = shared {
            g
        } else {
            let used = |g: u8| {
                self.topo
                    .iter()
                    .any(|(_, r)| r.ports().iter().any(|p| p.group == g))
            };
            (1..=MAX_GROUPS)
                .find(|g| !used(*g))
                .ok_or(Invalid::NoBandwidthGroup)?
        };
        if let Some(p) = self.topo.port_mut(input) {
            p.group = group;
        }
        Ok(group)
    }

    fn detach_group(&mut self, input: PortRef) {
        if let Some(p) = self.topo.port_mut(input) {
            p.group = 0;
        }
    }

    /// `tb_tunnel_one_dp()`: the DP IN's resource, a bandwidth group, the
    /// unused USB3 bandwidth released, the available bandwidth, the tunnel
    /// (on the secondary lane of unbonded links for the first DP tunnel),
    /// activated; then the first DPRX look. Undone step by step on failure.
    async fn tunnel_one_dp<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        input: PortRef,
        output: PortRef,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        let link_nr = u8::from(!self.tunnels().any(|t| t.kind == Kind::Dp));
        if let Err(e) = self.alloc_dp_resource(hal, ctl, input, true).await {
            log!(hal, Debug, "no resource available for DP IN, not tunneling");
            return if is_gone(&e) { Err(e) } else { Ok(changes) };
        }
        let group = match self.attach_group(input, output) {
            Ok(g) => g,
            Err(e) => {
                log!(hal, Warn, "no available bandwidth groups");
                let r = self.alloc_dp_resource(hal, ctl, input, false).await;
                let route = r_route(self, input.router);
                tolerate(
                    hal,
                    Wait::DpTunnel {
                        route,
                        port: input.port,
                    },
                    r,
                )?;
                return Err(e);
            }
        };
        let r = async {
            self.release_unused_usb3(hal, ctl, input, output).await?;
            let r = async {
                let max = self.available_bandwidth(hal, ctl, input, output).await?;
                let mut t = Tunnel::alloc_dp(
                    &mut self.topo,
                    self.allowed,
                    input,
                    output,
                    link_nr,
                    max,
                    group,
                    self.cm_id,
                )?;
                if let Err(e) =
                    tunnel::activate(hal, ctl, &self.timeouts, &mut self.topo, &mut t).await
                {
                    log!(hal, Info, "DP tunnel activation failed, aborting");
                    t.free(&mut self.topo);
                    return Err(e);
                }
                if let Err(e) = self.store(&t) {
                    let d =
                        tunnel::deactivate(hal, ctl, &self.timeouts, &mut self.topo, &mut t).await;
                    t.free(&mut self.topo);
                    d?;
                    return Err(e);
                }
                Ok(())
            }
            .await;
            if r.is_err() {
                let c = self.reclaim_usb3(hal, ctl, input, output).await;
                if matches!(c, Err(Error::Gone)) {
                    return c;
                }
            }
            r
        }
        .await;
        if let Err(e) = r {
            self.detach_group(input);
            if !is_gone(&e) {
                let d = self.alloc_dp_resource(hal, ctl, input, false).await;
                tolerate(
                    hal,
                    Wait::DpTunnel {
                        route: r_route(self, input.router),
                        port: input.port,
                    },
                    d,
                )?;
            }
            return Err(e);
        }
        changes.tunnels_up += 1;
        // tb_dp_dprx_start() queues the first look at once.
        if let Some(i) =
            (0..T).find(|i| self.tunnels[*i].is_some_and(|t| t.kind == Kind::Dp && t.src == input))
        {
            let mut t = self.tunnels[i].ok_or(Invalid::State)?;
            let state = tunnel::dprx(hal, ctl, &self.timeouts, &self.topo, &mut t).await?;
            self.tunnels[i] = Some(t);
            if state == Dprx::Done {
                changes.tunnels_down += self.dp_tunnel_active(hal, ctl, i).await?;
            }
        }
        Ok(changes)
    }

    /// `tb_deactivate_and_free_tunnel()` for slot `i`: down, out of the
    /// table, HopIDs back; for DP the group detached and the DP IN's
    /// resource given back; for DP and USB3 the USB3 bandwidth reclaimed.
    pub(super) async fn deactivate_and_free<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        i: usize,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let Some(mut t) = self.tunnels[i] else {
            return Ok(());
        };
        let r = tunnel::deactivate(hal, ctl, &self.timeouts, &mut self.topo, &mut t).await;
        t.free(&mut self.topo);
        self.tunnels[i] = None;
        r?;
        let live = self.topo.get(t.src.router).is_some_and(|r| !r.unplugged);
        if t.kind == Kind::Dp {
            self.detach_group(t.src);
            if live {
                let d = self.alloc_dp_resource(hal, ctl, t.src, false).await;
                let route = r_route(self, t.src.router);
                tolerate(
                    hal,
                    Wait::DpTunnel {
                        route,
                        port: t.src.port,
                    },
                    d,
                )?;
            }
        }
        if matches!(t.kind, Kind::Dp | Kind::Usb3) {
            self.reclaim_usb3(hal, ctl, t.src, t.dst).await?;
        }
        Ok(())
    }

    // ---------------------------------------------------------------
    // Bandwidth
    // ---------------------------------------------------------------

    /// `tb_find_first_usb3_tunnel()`: the host router's USB3 tunnel down
    /// the host router USB4 port that leads to the deeper of the two ends.
    fn first_usb3_tunnel(&self, src: PortRef, dst: PortRef) -> Option<usize> {
        let deep = if direction_downstream(&self.topo, src, dst) {
            dst.router
        } else {
            src.router
        };
        let route = self.topo.get(deep)?.route;
        if route.is_root() {
            return None;
        }
        let root = self.root?;
        let host = self.topo.get(root)?;
        let idx = host.usb4_port_index(route.port_at(0));
        let down = PortRef::new(root, host.nth_port(AdapterType::Usb3Down, idx)?);
        (0..T).find(|i| self.tunnels[*i].is_some_and(|t| t.kind == Kind::Usb3 && t.src == down))
    }

    /// `tb_maximum_bandwidth()` of the link at lane adapter `at`, both
    /// directions: an upstream adapter from its router's link attributes,
    /// a downstream one from `LANE_ADP_CS_1`.
    async fn link_max<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>, at: PortRef) -> Result<u32>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(at.router)?;
        if r.is_upstream(at.port) {
            return Ok(link_bandwidth(r.link_speed, r.link_width));
        }
        let route = r.route;
        let cap = r.port(at.port).map_or(0, |p| p.cap_phy);
        if cap == 0 {
            return Err(Invalid::Port {
                route,
                port: at.port,
            }
            .into());
        }
        let mut v = [0u32];
        ctl.read(
            hal,
            route,
            Space::Port,
            at.port,
            cap + LANE_ADP_CS_1,
            &mut v,
        )
        .await?;
        let cs1 = LaneAdpCs1(v[0]);
        Ok(link_bandwidth(
            link_speed(cs1),
            cs1.get(LaneAdpCs1::CURRENT_WIDTH) as u8,
        ))
    }

    /// `tb_available_bandwidth()`: over every lane adapter between `src`
    /// and `dst`, the link's maximum less the first-hop USB3 tunnel's
    /// consumption (unless the path is that tunnel's) and every other DP
    /// tunnel crossing it; the minimum, `(up, down)`.
    pub(super) async fn available_bandwidth<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        src: PortRef,
        dst: PortRef,
    ) -> Result<(u32, u32)>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut ports = [PortRef::new(0, 0); 2 * crate::topology::TB_PATH_MAX_HOPS];
        let n = self
            .topo
            .ports_on_path(src, dst, &mut ports)
            .ok_or(Invalid::NoPath)?;
        let usb3 = self
            .first_usb3_tunnel(src, dst)
            .and_then(|i| self.tunnels[i]);
        let src_usb3_down = self
            .topo
            .port(src)
            .is_some_and(|p| p.kind == AdapterType::Usb3Down);
        let dst_usb3_up = self
            .topo
            .port(dst)
            .is_some_and(|p| p.kind == AdapterType::Usb3Up);
        let (mut up, mut down) = (MAX_LINK_BW, MAX_LINK_BW);
        for &at in &ports[..n] {
            if !self
                .topo
                .port(at)
                .is_some_and(crate::topology::Port::is_lane)
            {
                continue;
            }
            let max = i64::from(self.link_max(hal, ctl, at).await?);
            let (mut mu, mut md) = (max, max);
            if let Some(t) = usb3
                && !src_usb3_down
                && !dst_usb3_up
                && let Some((au, ad)) = t.allocated
            {
                mu -= i64::from(usb3_consumed(au, self.allowed.pcie));
                md -= i64::from(usb3_consumed(ad, self.allowed.pcie));
            }
            for i in 0..T {
                let Some(t) = self.tunnels[i] else { continue };
                if t.kind != Kind::Dp
                    || t.is_invalid(&self.topo)
                    || !t.uses(at)
                    || (t.src == src && t.dst == dst)
                {
                    continue;
                }
                let (cu, cd) = tunnel::dp_consumed(hal, ctl, &self.topo, &t).await?;
                mu -= i64::from(cu);
                md -= i64::from(cd);
            }
            up = up.min(u32::try_from(mu.max(0)).unwrap_or(u32::MAX));
            down = down.min(u32::try_from(md.max(0)).unwrap_or(u32::MAX));
        }
        Ok((up, down))
    }

    /// `tb_release_unused_usb3_bandwidth()`: the first-hop USB3 tunnel's
    /// allocation down to what it consumes.
    pub(super) async fn release_unused_usb3<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        src: PortRef,
        dst: PortRef,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let Some(i) = self.first_usb3_tunnel(src, dst) else {
            return Ok(());
        };
        let Some(t) = self.tunnels[i]
            .filter(|t| t.active && t.allocated.is_some() && !t.is_invalid(&self.topo))
        else {
            return Ok(());
        };
        let got =
            tunnel::usb3_release_bandwidth(hal, ctl, &self.timeouts, &self.topo, t.src).await?;
        if let Some(t) = &mut self.tunnels[i] {
            t.allocated = Some(got);
        }
        Ok(())
    }

    /// `tb_reclaim_usb3_bandwidth()`: the first-hop USB3 tunnel takes back
    /// what is available along its path, up to 90 % of the USB3 link rate
    /// and never less than it has. Failures are what Linux logs.
    pub(super) async fn reclaim_usb3<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        src: PortRef,
        dst: PortRef,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let Some(i) = self.first_usb3_tunnel(src, dst) else {
            return Ok(());
        };
        let Some(t) = self.tunnels[i].filter(|t| t.active && !t.is_invalid(&self.topo)) else {
            return Ok(());
        };
        let Some((au, ad)) = t.allocated else {
            return Ok(());
        };
        let route = r_route(self, t.dst.router);
        let r = async {
            let (avail_up, avail_down) = self.available_bandwidth(hal, ctl, t.src, t.dst).await?;
            let max = tunnel::usb3_max_rate(hal, ctl, &self.topo, t.dst, t.src).await?;
            if au >= max && ad >= max {
                return Ok(());
            }
            let want_up = max.min(avail_up).max(au);
            let want_down = max.min(avail_down).max(ad);
            if (want_up, want_down) == (au, ad) {
                return Ok(());
            }
            let got = tunnel::usb3_allocate_bandwidth(
                hal,
                ctl,
                &self.timeouts,
                &self.topo,
                t.src,
                (want_up, want_down),
            )
            .await?;
            if let Some(t) = &mut self.tunnels[i] {
                t.allocated = Some(got);
            }
            Ok(())
        }
        .await;
        tolerate(hal, Wait::Usb3Bandwidth { route }, r)
    }

    /// `tb_recalc_estimated_bandwidth()`: for each group, every DP IN in
    /// bandwidth allocation mode gets the bandwidth available to its
    /// tunnel as its estimate, with the USB3 tunnel's unused bandwidth
    /// released around the calculation. Failures are logged.
    pub(super) async fn recalc_estimated<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        for g in 1..=MAX_GROUPS {
            let mut first: Option<(PortRef, PortRef)> = None;
            for i in 0..T {
                let Some(t) = self.tunnels[i] else { continue };
                if t.kind != Kind::Dp || self.topo.port(t.src).map_or(0, |p| p.group) != g {
                    continue;
                }
                let route = r_route(self, t.src.router);
                let what = Wait::DpTunnel {
                    route,
                    port: t.src.port,
                };
                let r = async {
                    let input = DpPort::at(&self.topo, t.src)?;
                    if !input.bw_mode_enabled(hal, ctl).await? {
                        return Ok(());
                    }
                    if first.is_none() {
                        first = Some((t.src, t.dst));
                        self.release_unused_usb3(hal, ctl, t.src, t.dst).await?;
                    }
                    let (up, down) = self.available_bandwidth(hal, ctl, t.src, t.dst).await?;
                    let est = if t.downstream(&self.topo) { down } else { up };
                    input.set_estimated(hal, ctl, est).await
                }
                .await;
                tolerate(hal, what, r)?;
            }
            if let Some((s, d)) = first {
                self.reclaim_usb3(hal, ctl, s, d).await?;
            }
        }
        Ok(())
    }

    // ---------------------------------------------------------------
    // DPRX and bandwidth requests
    // ---------------------------------------------------------------

    /// Look once at every DP tunnel waiting for its DPRX read: done, it is
    /// active (`tb_dp_tunnel_active()`: its consumption read or the tunnel
    /// torn down, the USB3 bandwidth reclaimed, estimates recomputed, the
    /// TMU accuracy raised); past [`Timeouts::dprx`](crate::Timeouts::dprx)
    /// the DP IN stops being a resource ("DPRX negotiation failed").
    pub(super) async fn poll_dprx<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        for i in 0..T {
            let Some(mut t) = self.tunnels[i] else {
                continue;
            };
            if t.kind != Kind::Dp || t.dp.dprx_until.is_none() {
                continue;
            }
            let state = tunnel::dprx(hal, ctl, &self.timeouts, &self.topo, &mut t).await?;
            self.tunnels[i] = Some(t);
            match state {
                Dprx::Pending => changes.dp_pending += 1,
                Dprx::TimedOut => {
                    log!(hal, Warn, "DP tunnel not active, tearing down");
                    changes.add(self.dp_resource_unavailable(hal, ctl, t.src).await?);
                }
                Dprx::Done => changes.tunnels_down += self.dp_tunnel_active(hal, ctl, i).await?,
            }
        }
        Ok(changes)
    }

    /// `tb_dp_tunnel_active()` once tunnel `i`'s DPRX read is done: its
    /// consumption read (or, failing that, the tunnel torn down: returns
    /// 1), the USB3 bandwidth reclaimed, estimates recomputed, the TMU
    /// accuracy raised.
    async fn dp_tunnel_active<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        i: usize,
    ) -> Result<u8>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let Some(t) = self.tunnels[i] else {
            return Ok(0);
        };
        if let Err(e) = tunnel::dp_consumed(hal, ctl, &self.topo, &t).await {
            if is_gone(&e) {
                return Err(e);
            }
            log!(hal, Warn, "failed to read consumed bandwidth, tearing down");
            self.deactivate_and_free(hal, ctl, i).await?;
            return Ok(1);
        }
        self.reclaim_usb3(hal, ctl, t.src, t.dst).await?;
        self.recalc_estimated(hal, ctl).await?;
        self.increase_tmu_accuracy(hal, ctl).await?;
        Ok(0)
    }

    /// A DPTX bandwidth request (`TB_CFG_ERROR_DP_BW`,
    /// `tb_handle_dp_bandwidth_request()`): on a DP IN with a tunnel in
    /// bandwidth allocation mode, the requested bandwidth allocated if the
    /// links have it (else the old allocation written back, which fails
    /// the request on the graphics side); no request pending means the
    /// DPTX just enabled the mode, so estimates are recomputed. A request
    /// for a tunnel still waiting for its DPRX read is dropped (Linux
    /// retries it a few times 50 ms apart).
    pub(super) async fn dp_bandwidth_request<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        route: crate::wire::Route,
        port: u8,
    ) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut changes = Changes::default();
        if !self.hotplug_active {
            return Ok(changes);
        }
        let Some(id) = self.topo.find(route) else {
            log!(
                hal,
                Warn,
                "bandwidth request from non-existent router {}",
                route
            );
            return Ok(changes);
        };
        let at = PortRef::new(id, port);
        if !self
            .topo
            .port(at)
            .is_some_and(|p| p.kind == AdapterType::DpIn)
        {
            log!(
                hal,
                Warn,
                "bandwidth request to non-DP IN adapter {}:{}",
                route,
                port
            );
            return Ok(changes);
        }
        let Some(i) =
            (0..T).find(|i| self.tunnels[*i].is_some_and(|t| t.kind == Kind::Dp && t.src == at))
        else {
            log!(hal, Warn, "{}:{} failed to find tunnel", route, port);
            return Ok(changes);
        };
        let input = DpPort::at(&self.topo, at)?;
        if !input.bw_mode_enabled(hal, ctl).await? {
            if let Some(t) = &mut self.tunnels[i] {
                t.dp.bw_mode = false;
            }
            return Ok(changes);
        }
        let Some(requested) = input.requested(hal, ctl).await? else {
            self.recalc_estimated(hal, ctl).await?;
            return Ok(changes);
        };
        let r = self.alloc_dp_bandwidth(hal, ctl, i, requested).await;
        match r {
            Ok(()) => {
                self.recalc_estimated(hal, ctl).await?;
                changes.add(self.tunnel_dp(hal, ctl).await?);
            }
            Err(e) if is_gone(&e) => return Err(e),
            Err(e) => hw::ignore(hal, Wait::DpTunnel { route, port }, Err::<(), _>(e)),
        }
        Ok(changes)
    }

    /// Write allocation `bw` (capped at the rounded maximum) to tunnel
    /// `i`'s DP IN (`tb_dp_alloc_bandwidth()`); from now on its bandwidth
    /// is read through the allocation registers.
    async fn set_dp_allocation<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        i: usize,
        bw: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let t = self.tunnels[i].ok_or(Invalid::State)?;
        let input = DpPort::at(&self.topo, t.src)?;
        if !input.bw_mode_enabled(hal, ctl).await? {
            return Err(Invalid::State.into());
        }
        let (_, rounded) = tunnel::dp_max_bw(hal, ctl, &input).await?;
        input
            .allocate(hal, ctl, &self.timeouts, bw.min(rounded))
            .await?;
        if let Some(t) = &mut self.tunnels[i] {
            t.dp.bw_mode = true;
        }
        Ok(())
    }

    /// `tb_alloc_dp_bandwidth()` for a request of `requested` Mb/s in the
    /// tunnel's direction.
    async fn alloc_dp_bandwidth<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        i: usize,
        requested: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let t = self.tunnels[i].ok_or(Invalid::State)?;
        if !t.active {
            return Err(Invalid::State.into());
        }
        let input = DpPort::at(&self.topo, t.src)?;
        let downstream = t.downstream(&self.topo);
        // tb_dp_allocated_bandwidth()
        let allocated = if t.dp.bw_mode && input.bw_mode_enabled(hal, ctl).await? {
            tunnel::dp_allocated_bw(hal, ctl, &input).await?
        } else {
            let (u, d) = tunnel::dp_consumed(hal, ctl, &self.topo, &t).await?;
            if downstream { d } else { u }
        };
        let (max, rounded) = tunnel::dp_max_bw(hal, ctl, &input).await?;
        let corrected = if requested == rounded { max } else { requested };
        let no_bw = Error::from(Fault::NoBandwidth {
            route: input.route,
            port: input.port,
        });
        let result = if corrected > rounded {
            Err(no_bw)
        } else if corrected <= allocated {
            self.set_dp_allocation(hal, ctl, i, requested).await
        } else {
            let r = async {
                self.release_unused_usb3(hal, ctl, t.src, t.dst).await?;
                let (up, down) = self.available_bandwidth(hal, ctl, t.src, t.dst).await?;
                let available = if downstream { down } else { up };
                if available >= corrected {
                    self.set_dp_allocation(hal, ctl, i, requested).await
                } else {
                    Err(no_bw)
                }
            }
            .await;
            let c = self.reclaim_usb3(hal, ctl, t.src, t.dst).await;
            if matches!(c, Err(Error::Gone)) {
                return c;
            }
            r
        };
        if let Err(e) = result {
            if is_gone(&e) {
                return Err(e);
            }
            // "failing the request by rewriting allocated"
            let w = self.set_dp_allocation(hal, ctl, i, allocated).await;
            if matches!(w, Err(Error::Gone)) {
                return w;
            }
            return Err(e);
        }
        Ok(())
    }
}

fn r_route<const R: usize, const P: usize, const T: usize>(
    d: &Domain<R, P, T>,
    id: RouterId,
) -> crate::wire::Route {
    d.topo.get(id).map_or(crate::wire::Route::ROOT, |r| r.route)
}
