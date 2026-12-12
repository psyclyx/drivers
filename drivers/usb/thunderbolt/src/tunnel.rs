//! PCIe and USB3 tunnels (Linux `tunnel.c`): a pair of paths between a
//! downstream protocol adapter of one router and the upstream protocol
//! adapter of the router below it, plus the adapter enables around them.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Tunnel::alloc_pci`] | `tb_tunnel_alloc_pci()`, `tb_pci_init_path()`, `tb_pci_init_credits()` |
//! | [`Tunnel::alloc_usb3`] | `tb_tunnel_alloc_usb3()`, `tb_usb3_init_path()`, `tb_usb3_init_credits()` |
//! | [`activate`] | `tb_tunnel_activate()`: `pre_activate` (PCIe LTSSM detect, USB3 bandwidth), paths, `activate(true)` |
//! | [`deactivate`] | `tb_tunnel_deactivate()`: `activate(false)`, paths |
//! | [`Tunnel::free`] | `tb_tunnel_put()` → `tb_path_free()` |
//!
//! Both kinds use HopID 8 at their protocol adapters in both directions
//! (`TB_PCI_HOPID`, `TB_USB3_HOPID`).

use hw::{DmaBuffer, Hal, Mmio};

use crate::ctl::Ctl;
use crate::ctrl::Timeouts;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::path::{self, HopMask, Path, PathParams, tolerate};
use crate::topology::{PortRef, Topology};
use crate::wire::config::{
    ADP_PCIE_CS_0, ADP_PCIE_CS_1, ADP_USB3_CS_0, ADP_USB3_CS_1, ADP_USB3_CS_2, ADP_USB3_CS_3,
    ADP_USB3_CS_4, AdapterType, AdpPcieCs0, AdpPcieCs1, AdpUsb3Cs0, AdpUsb3Cs1, AdpUsb3Cs2,
    AdpUsb3Cs4, LTSSM_DETECT,
};
use crate::wire::ctl::Space;
use crate::wire::route::Route;
use crate::wire::usb4::{
    Allowed, available_credits, mbps_to_usb3_bw, pcie_hop_credits, usb3_bw_to_mbps,
    usb3_hop_credits, usb3_max_link_rate, usb3_scale,
};

/// PCIe adapters' HopID in both directions (`TB_PCI_HOPID`).
pub const TB_PCI_HOPID: u16 = 8;
/// USB3 adapters' HopID in both directions (`TB_USB3_HOPID`).
pub const TB_USB3_HOPID: u16 = 8;
/// `TB_PCI_PRIORITY`.
pub const TB_PCI_PRIORITY: u8 = 3;
/// `TB_PCI_WEIGHT`.
pub const TB_PCI_WEIGHT: u8 = 1;
/// `TB_USB3_PRIORITY`.
pub const TB_USB3_PRIORITY: u8 = 3;
/// `TB_USB3_WEIGHT`.
pub const TB_USB3_WEIGHT: u8 = 2;

/// Index of the downstream path (`TB_PCI_PATH_DOWN`, `TB_USB3_PATH_DOWN`).
pub const PATH_DOWN: usize = 0;
/// Index of the upstream path.
pub const PATH_UP: usize = 1;

/// What a tunnel carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    /// `TB_TUNNEL_PCI`.
    Pcie,
    /// `TB_TUNNEL_USB3`.
    Usb3,
}

/// A tunnel (`struct tb_tunnel`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tunnel {
    /// What it carries.
    pub kind: Kind,
    /// The downstream adapter (on the upper router; `src_port`).
    pub src: PortRef,
    /// The upstream adapter (on the lower router; `dst_port`).
    pub dst: PortRef,
    /// Downstream and upstream paths ([`PATH_DOWN`], [`PATH_UP`]).
    pub paths: [Path; 2],
    /// Activated.
    pub active: bool,
    /// USB3 from the host router: the isochronous bandwidth to allocate
    /// upstream and downstream, Mb/s (`allocated_up`/`allocated_down`),
    /// and what the router granted after activation.
    pub allocated: Option<(u32, u32)>,
}

/// The path settings of a PCIe or USB3 path (`tb_pci_init_path()`,
/// `tb_usb3_init_path()`): egress flow control at the source and inside,
/// ingress everywhere, no shared buffering.
const fn protocol_params(priority: u8, weight: u8) -> PathParams {
    PathParams {
        priority,
        weight,
        drop_packages: false,
        ingress_fc: HopMask::ALL,
        egress_fc: HopMask::SOURCE.or(HopMask::INTERNAL),
        ingress_shared_buffer: HopMask::NONE,
        egress_shared_buffer: HopMask::NONE,
        clear_fc: false,
    }
}

impl Tunnel {
    /// Allocate a PCIe tunnel between downstream adapter `down` and
    /// upstream adapter `up` (`tb_tunnel_alloc_pci()`): both paths, with
    /// credits per hop. `Fault::NoCredits` (Linux `-ENOSPC`) if a lane
    /// adapter with credit allocation has too few.
    pub fn alloc_pci<const R: usize, const P: usize>(
        topo: &mut Topology<R, P>,
        allowed: Allowed,
        up: PortRef,
        down: PortRef,
    ) -> Result<Self> {
        let mut paths = [Path::EMPTY; 2];
        paths[PATH_DOWN] = Path::alloc(topo, down, TB_PCI_HOPID, up, TB_PCI_HOPID)?;
        match Path::alloc(topo, up, TB_PCI_HOPID, down, TB_PCI_HOPID) {
            Ok(p) => paths[PATH_UP] = p,
            Err(e) => {
                paths[PATH_DOWN].free(topo);
                return Err(e);
            }
        }
        let mut t = Self {
            kind: Kind::Pcie,
            src: down,
            dst: up,
            paths,
            active: false,
            allocated: None,
        };
        for i in 0..2 {
            t.paths[i].params = protocol_params(TB_PCI_PRIORITY, TB_PCI_WEIGHT);
            for h in 0..t.paths[i].hops().len() {
                let in_port = t.paths[i].hops()[h].in_port;
                if let Some(c) = pci_credits(topo, allowed, in_port) {
                    t.paths[i].hops_mut()[h].initial_credits = c;
                } else {
                    let route = topo.get(in_port.router).map_or(Route::ROOT, |r| r.route);
                    t.free(topo);
                    return Err(Fault::NoCredits {
                        route,
                        port: in_port.port,
                    }
                    .into());
                }
            }
        }
        Ok(t)
    }

    /// Allocate a USB3 tunnel (`tb_tunnel_alloc_usb3()`). From the host
    /// router, `bandwidth` is the `(up, down)` Mb/s to allocate before
    /// the paths go up (`tb_usb3_pre_activate()`).
    pub fn alloc_usb3<const R: usize, const P: usize>(
        topo: &mut Topology<R, P>,
        up: PortRef,
        down: PortRef,
        bandwidth: Option<(u32, u32)>,
    ) -> Result<Self> {
        let mut paths = [Path::EMPTY; 2];
        paths[PATH_DOWN] = Path::alloc(topo, down, TB_USB3_HOPID, up, TB_USB3_HOPID)?;
        match Path::alloc(topo, up, TB_USB3_HOPID, down, TB_USB3_HOPID) {
            Ok(p) => paths[PATH_UP] = p,
            Err(e) => {
                paths[PATH_DOWN].free(topo);
                return Err(e);
            }
        }
        let mut t = Self {
            kind: Kind::Usb3,
            src: down,
            dst: up,
            paths,
            active: false,
            allocated: bandwidth,
        };
        for path in &mut t.paths {
            path.params = protocol_params(TB_USB3_PRIORITY, TB_USB3_WEIGHT);
            for h in path.hops_mut() {
                let (lane, bonded, alloc) = topo
                    .get(h.in_port.router)
                    .and_then(|r| {
                        r.port(h.in_port.port)
                            .map(|p| (p.is_lane(), p.bonded, r.credits))
                    })
                    .unwrap_or((false, false, crate::wire::usb4::Credits::default()));
                let max = alloc.allocation.then_some(alloc.max_usb3);
                h.initial_credits = usb3_hop_credits(lane, bonded, max).min(127) as u8;
            }
        }
        Ok(t)
    }

    /// Give every HopID back (`tb_tunnel_put()`).
    pub fn free<const R: usize, const P: usize>(&mut self, topo: &mut Topology<R, P>) {
        for p in &mut self.paths {
            p.free(topo);
        }
    }

    /// Does a path cross a router that is gone (`tb_tunnel_is_invalid()`)?
    #[must_use]
    pub fn is_invalid<const R: usize, const P: usize>(&self, topo: &Topology<R, P>) -> bool {
        self.paths.iter().any(|p| p.is_invalid(topo))
    }

    /// Does the tunnel use adapter `port` (`tb_tunnel_port_on_path()`)?
    #[must_use]
    pub fn uses(&self, port: PortRef) -> bool {
        self.paths.iter().any(|p| p.uses(port))
    }
}

/// `tb_pci_init_credits()` for a hop entering at `port`.
fn pci_credits<const R: usize, const P: usize>(
    topo: &Topology<R, P>,
    allowed: Allowed,
    port: PortRef,
) -> Option<u8> {
    let r = topo.get(port.router)?;
    let p = r.port(port.port)?;
    let alloc = (p.is_lane() && r.credits.allocation).then(|| {
        let (avail, _) = available_credits(p.total_credits, p.ctl_credits, &r.credits, allowed);
        (r.credits.max_pcie, avail)
    });
    pcie_hop_credits(p.is_lane(), p.bonded, alloc).map(|c| c.min(127) as u8)
}

/// An adapter's route and capability offset, checked to be of a type.
fn adapter<const R: usize, const P: usize>(
    topo: &Topology<R, P>,
    p: PortRef,
    kinds: &[AdapterType],
) -> Result<(Route, u16, u8)> {
    let r = topo.get(p.router).ok_or(Invalid::Router(p.router))?;
    let port = r.port(p.port).ok_or(Invalid::Port {
        route: r.route,
        port: p.port,
    })?;
    if !kinds.contains(&port.kind) || port.cap_adap == 0 {
        return Err(Invalid::AdapterType {
            route: r.route,
            port: p.port,
        }
        .into());
    }
    Ok((r.route, port.cap_adap, r.header.usb4_version()))
}

const PCIE: [AdapterType; 2] = [AdapterType::PcieDown, AdapterType::PcieUp];
const USB3: [AdapterType; 2] = [AdapterType::Usb3Down, AdapterType::Usb3Up];

/// `tb_pci_port_enable()`: `ADP_PCIE_CS_0` is written whole, `PE` or 0.
pub async fn pci_port_enable<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    p: PortRef,
    enable: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (route, cap, _) = adapter(topo, p, &PCIE)?;
    let w = AdpPcieCs0(0).with(AdpPcieCs0::PE, u32::from(enable));
    ctl.write(
        hal,
        route,
        Space::Port,
        p.port,
        cap + ADP_PCIE_CS_0,
        &[w.raw()],
    )
    .await
}

/// `tb_pci_port_is_enabled()`.
pub async fn pci_port_is_enabled<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    p: PortRef,
) -> Result<bool>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (route, cap, _) = adapter(topo, p, &PCIE)?;
    let mut w = [0u32];
    ctl.read(hal, route, Space::Port, p.port, cap + ADP_PCIE_CS_0, &mut w)
        .await?;
    Ok(AdpPcieCs0(w[0]).is_set(AdpPcieCs0::PE))
}

/// `tb_usb3_port_enable()`: `ADP_USB3_CS_0` is written whole: `PE | V`
/// or `V`.
pub async fn usb3_port_enable<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    p: PortRef,
    enable: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (route, cap, _) = adapter(topo, p, &USB3)?;
    let w = AdpUsb3Cs0(0)
        .with(AdpUsb3Cs0::V, 1)
        .with(AdpUsb3Cs0::PE, u32::from(enable));
    ctl.write(
        hal,
        route,
        Space::Port,
        p.port,
        cap + ADP_USB3_CS_0,
        &[w.raw()],
    )
    .await
}

/// Wait for a USB4 PCIe adapter's LTSSM to reach Detect
/// (`tb_pci_port_ltssm_state_detect()`); nothing on a pre-USB4 router.
async fn pci_ltssm_detect<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    timeouts: &Timeouts,
    topo: &Topology<R, P>,
    at: PortRef,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (route, cap, usb4) = adapter(topo, at, &PCIE)?;
    if usb4 == 0 {
        return Ok(());
    }
    let mut w = hw::wait::Paced::start(
        hal,
        Wait::Ltssm {
            route,
            port: at.port,
        },
        timeouts.ltssm,
    );
    loop {
        let mut v = [0u32];
        ctl.read(
            hal,
            route,
            Space::Port,
            at.port,
            cap + ADP_PCIE_CS_0,
            &mut v,
        )
        .await?;
        if AdpPcieCs0(v[0]).get(AdpPcieCs0::LTSSM) == LTSSM_DETECT {
            w.ready(());
            return Ok(());
        }
        w.not_yet(v[0]).await?;
    }
}

/// `tb_pci_set_ext_encapsulation()`: only between USB4 v2 routers on a
/// Gen 4 link (never here: the CM does not configure Gen 4 links, so
/// this always leaves `EE` alone); kept for the sequence.
async fn pci_ext_encapsulation<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    t: &Tunnel,
    enable: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (_, _, vs) = adapter(topo, t.src, &PCIE)?;
    let (_, _, vd) = adapter(topo, t.dst, &PCIE)?;
    let gen4 = topo.get(t.dst.router).is_some_and(|r| r.link_speed >= 40);
    if vs < 2 || vd < 2 || (enable && !gen4) {
        return Ok(());
    }
    for p in [t.src, t.dst] {
        let (route, cap, _) = adapter(topo, p, &PCIE)?;
        let mut v = [0u32];
        ctl.read(hal, route, Space::Port, p.port, cap + ADP_PCIE_CS_1, &mut v)
            .await?;
        let w = AdpPcieCs1(v[0]).with(AdpPcieCs1::EE, u32::from(enable));
        ctl.write(
            hal,
            route,
            Space::Port,
            p.port,
            cap + ADP_PCIE_CS_1,
            &[w.raw()],
        )
        .await?;
    }
    Ok(())
}

/// `usb4_usb3_port_cm_request()`: set or clear `ADP_USB3_CS_2.CMR`, then
/// wait for `ADP_USB3_CS_1.HCA` to follow.
async fn usb3_cm_request<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    route: Route,
    port: u8,
    cap: u16,
    request: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let mut v = [0u32];
    ctl.read(hal, route, Space::Port, port, cap + ADP_USB3_CS_2, &mut v)
        .await?;
    let w = AdpUsb3Cs2(v[0]).with(AdpUsb3Cs2::CMR, u32::from(request));
    ctl.write(
        hal,
        route,
        Space::Port,
        port,
        cap + ADP_USB3_CS_2,
        &[w.raw()],
    )
    .await?;
    let mut paced = hw::wait::Paced::start(hal, Wait::Usb3Ack { route, port }, t.usb3_ack);
    loop {
        ctl.read(hal, route, Space::Port, port, cap + ADP_USB3_CS_1, &mut v)
            .await?;
        if AdpUsb3Cs1(v[0]).is_set(AdpUsb3Cs1::HCA) == request {
            paced.ready(());
            return Ok(());
        }
        paced.not_yet(v[0]).await?;
    }
}

/// Allocate `(up, down)` Mb/s of isochronous USB3 bandwidth on the host
/// router's USB3 downstream adapter (`usb4_usb3_port_allocate_bandwidth()`):
/// the CM request handshake around reading what is consumed and writing
/// the larger of that and the request. Returns what was allocated.
pub async fn usb3_allocate_bandwidth<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    timeouts: &Timeouts,
    topo: &Topology<R, P>,
    at: PortRef,
    want: (u32, u32),
) -> Result<(u32, u32)>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (route, cap, _) = adapter(topo, at, &[AdapterType::Usb3Down])?;
    if !route.is_root() {
        return Err(Invalid::AdapterType {
            route,
            port: at.port,
        }
        .into());
    }
    let port = at.port;
    usb3_cm_request(hal, ctl, timeouts, route, port, cap, true).await?;
    let done = async {
        let mut v = [0u32];
        let mut s = [0u32];
        ctl.read(hal, route, Space::Port, port, cap + ADP_USB3_CS_1, &mut v)
            .await?;
        ctl.read(hal, route, Space::Port, port, cap + ADP_USB3_CS_3, &mut s)
            .await?;
        let scale = (s[0] & 0x3f) as u8;
        let consumed = AdpUsb3Cs1(v[0]);
        let up = want
            .0
            .max(usb3_bw_to_mbps(consumed.get(AdpUsb3Cs1::CUBW), scale));
        let down = want
            .1
            .max(usb3_bw_to_mbps(consumed.get(AdpUsb3Cs1::CDBW), scale));
        // usb4_usb3_port_write_allocated_bandwidth()
        let scale = usb3_scale(up.max(down)).ok_or(Invalid::Length(0))?;
        ctl.write(
            hal,
            route,
            Space::Port,
            port,
            cap + ADP_USB3_CS_3,
            &[u32::from(scale)],
        )
        .await?;
        ctl.read(hal, route, Space::Port, port, cap + ADP_USB3_CS_2, &mut v)
            .await?;
        let w = AdpUsb3Cs2(v[0])
            .with(AdpUsb3Cs2::AUBW, mbps_to_usb3_bw(up, scale) as u32)
            .with(AdpUsb3Cs2::ADBW, mbps_to_usb3_bw(down, scale) as u32);
        ctl.write(
            hal,
            route,
            Space::Port,
            port,
            cap + ADP_USB3_CS_2,
            &[w.raw()],
        )
        .await?;
        Ok::<_, Error>((up, down))
    }
    .await;
    let clear = usb3_cm_request(hal, ctl, timeouts, route, port, cap, false).await;
    match (done, clear) {
        (Err(e), _) | (Ok(_), Err(e)) => Err(e),
        (Ok(v), Ok(())) => Ok(v),
    }
}

/// The USB3 link rate both ends support, 90 % of it: what
/// `tb_tunnel_alloc_usb3()` caps a host tunnel's isochronous bandwidth at
/// ("we allow bandwidth which is not higher than 90% of maximum supported
/// bandwidth by USB3 adapters").
pub async fn usb3_max_rate<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    up: PortRef,
    down: PortRef,
) -> Result<u32>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let mut rate = u32::MAX;
    for p in [down, up] {
        let (route, cap, _) = adapter(topo, p, &USB3)?;
        let mut v = [0u32];
        ctl.read(hal, route, Space::Port, p.port, cap + ADP_USB3_CS_4, &mut v)
            .await?;
        rate = rate.min(usb3_max_link_rate(AdpUsb3Cs4(v[0]).get(AdpUsb3Cs4::MSLR)));
    }
    Ok(rate * 90 / 100)
}

/// Bring a tunnel up (`tb_tunnel_activate()`): any activated path torn
/// down first; `pre_activate` (PCIe: both adapters' LTSSM in Detect; USB3
/// from the host: the bandwidth allocation); both paths; then the
/// adapters (PCIe: extended encapsulation, upstream then downstream
/// adapter enabled; USB3: downstream then upstream). On a failure after
/// the paths the tunnel is torn down again.
pub async fn activate<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    topo: &Topology<R, P>,
    tunnel: &mut Tunnel,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    for p in &mut tunnel.paths {
        if p.activated {
            path::deactivate(hal, ctl, t, topo, p).await?;
        }
    }
    match tunnel.kind {
        Kind::Pcie => {
            pci_ltssm_detect(hal, ctl, t, topo, tunnel.src).await?;
            pci_ltssm_detect(hal, ctl, t, topo, tunnel.dst).await?;
        }
        Kind::Usb3 => {
            if let Some(want) = tunnel.allocated {
                let got = usb3_allocate_bandwidth(hal, ctl, t, topo, tunnel.src, want).await?;
                tunnel.allocated = Some(got);
            }
        }
    }
    for i in 0..2 {
        if let Err(e) = path::activate(hal, ctl, t, topo, &mut tunnel.paths[i]).await {
            let d = deactivate(hal, ctl, t, topo, tunnel).await;
            return Err(if matches!(d, Err(Error::Gone)) {
                Error::Gone
            } else {
                e
            });
        }
    }
    let r = async {
        match tunnel.kind {
            Kind::Pcie => {
                pci_ext_encapsulation(hal, ctl, topo, tunnel, true).await?;
                pci_port_enable(hal, ctl, topo, tunnel.dst, true).await?;
                pci_port_enable(hal, ctl, topo, tunnel.src, true).await
            }
            Kind::Usb3 => {
                usb3_port_enable(hal, ctl, topo, tunnel.src, true).await?;
                usb3_port_enable(hal, ctl, topo, tunnel.dst, true).await
            }
        }
    }
    .await;
    if let Err(e) = r {
        let d = deactivate(hal, ctl, t, topo, tunnel).await;
        return Err(if matches!(d, Err(Error::Gone)) {
            Error::Gone
        } else {
            e
        });
    }
    tunnel.active = true;
    Ok(())
}

/// Take a tunnel down (`tb_tunnel_deactivate()`): the adapters
/// (`activate(false)`: PCIe downstream adapter, then upstream, which may
/// be unplugged; USB3 likewise), then every activated path. Failures are
/// what Linux ignores; a vanished NHI is returned.
pub async fn deactivate<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    topo: &Topology<R, P>,
    tunnel: &mut Tunnel,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let live = |p: PortRef| topo.get(p.router).is_some_and(|r| !r.unplugged);
    for p in [tunnel.src, tunnel.dst] {
        if !live(p) {
            continue;
        }
        let r = match tunnel.kind {
            Kind::Pcie => pci_port_enable(hal, ctl, topo, p, false).await,
            Kind::Usb3 => usb3_port_enable(hal, ctl, topo, p, false).await,
        };
        let route = topo.get(p.router).map_or(Route::ROOT, |r| r.route);
        tolerate(
            hal,
            Wait::Teardown {
                route,
                port: p.port,
            },
            r,
        )?;
    }
    if tunnel.kind == Kind::Pcie && live(tunnel.src) && live(tunnel.dst) {
        let r = pci_ext_encapsulation(hal, ctl, topo, tunnel, false).await;
        let route = topo.get(tunnel.src.router).map_or(Route::ROOT, |r| r.route);
        tolerate(
            hal,
            Wait::Teardown {
                route,
                port: tunnel.src.port,
            },
            r,
        )?;
    }
    for p in &mut tunnel.paths {
        if p.activated {
            path::deactivate(hal, ctl, t, topo, p).await?;
        }
    }
    tunnel.active = false;
    Ok(())
}
