//! Tunnels (Linux `tunnel.c`): PCIe and USB3 tunnels, a pair of paths
//! between a downstream protocol adapter of one router and the upstream
//! protocol adapter of the router below it; DisplayPort tunnels, three
//! paths (video and AUX out, AUX back) between a DP IN and a DP OUT
//! adapter anywhere in the domain; plus the adapter enables around them.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Tunnel::alloc_pci`] | `tb_tunnel_alloc_pci()`, `tb_pci_init_path()`, `tb_pci_init_credits()` |
//! | [`Tunnel::alloc_usb3`] | `tb_tunnel_alloc_usb3()`, `tb_usb3_init_path()`, `tb_usb3_init_credits()` |
//! | [`Tunnel::alloc_dp`] | `tb_tunnel_alloc_dp()`, `tb_dp_init_video_path()`, `tb_dp_init_aux_path()` and their credits |
//! | [`activate`] | `tb_tunnel_activate()`: `pre_activate` (PCIe LTSSM detect, USB3 bandwidth, DP capability exchange and bandwidth allocation mode), paths, `activate(true)` |
//! | [`deactivate`] | `tb_tunnel_deactivate()`: `activate(false)`, paths, `post_deactivate` |
//! | [`dprx`] | `tb_dp_dprx_work()`: has the graphics driver read the DPRX capabilities? |
//! | [`dp_consumed`] | `tb_dp_consumed_bandwidth()` |
//! | [`usb3_release_bandwidth`] | `usb4_usb3_port_release_bandwidth()` |
//! | [`Tunnel::free`] | `tb_tunnel_put()` → `tb_path_free()` |
//!
//! PCIe and USB3 use HopID 8 at their protocol adapters in both
//! directions (`TB_PCI_HOPID`, `TB_USB3_HOPID`); DP video HopID 9 and
//! AUX HopID 8 (`TB_DP_VIDEO_HOPID`, `TB_DP_AUX_TX_HOPID`,
//! `TB_DP_AUX_RX_HOPID`).

use hw::{DmaBuffer, Hal, Instant, Mmio};

use crate::ctl::Ctl;
use crate::ctrl::Timeouts;
use crate::dp::DpPort;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::path::{self, HopMask, Path, PathParams, tolerate};
use crate::topology::{PortRef, Topology};
use crate::wire::config::{
    ADP_PCIE_CS_0, ADP_PCIE_CS_1, ADP_USB3_CS_0, ADP_USB3_CS_1, ADP_USB3_CS_2, ADP_USB3_CS_3,
    ADP_USB3_CS_4, AdapterType, AdpCs4, AdpPcieCs0, AdpPcieCs1, AdpUsb3Cs0, AdpUsb3Cs1, AdpUsb3Cs2,
    AdpUsb3Cs4, DpCap, LTSSM_DETECT,
};
use crate::wire::ctl::Space;
use crate::wire::dp::{self as wdp, bandwidth, cap_lanes, cap_rate, cap_rate_ext};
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
/// `TB_DP_AUX_TX_HOPID` and `TB_DP_AUX_RX_HOPID`.
pub const TB_DP_AUX_HOPID: u16 = 8;
/// `TB_DP_VIDEO_HOPID`.
pub const TB_DP_VIDEO_HOPID: u16 = 9;
/// `TB_DP_VIDEO_PRIORITY`.
pub const TB_DP_VIDEO_PRIORITY: u8 = 1;
/// `TB_DP_VIDEO_WEIGHT`.
pub const TB_DP_VIDEO_WEIGHT: u8 = 1;
/// `TB_DP_AUX_PRIORITY`.
pub const TB_DP_AUX_PRIORITY: u8 = 2;
/// `TB_DP_AUX_WEIGHT`.
pub const TB_DP_AUX_WEIGHT: u8 = 1;

/// Index of the downstream path (`TB_PCI_PATH_DOWN`, `TB_USB3_PATH_DOWN`).
pub const PATH_DOWN: usize = 0;
/// Index of the upstream path.
pub const PATH_UP: usize = 1;
/// `TB_DP_VIDEO_PATH_OUT`.
pub const DP_VIDEO: usize = 0;
/// `TB_DP_AUX_PATH_OUT`.
pub const DP_AUX_OUT: usize = 1;
/// `TB_DP_AUX_PATH_IN`.
pub const DP_AUX_IN: usize = 2;

/// What a tunnel carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    /// `TB_TUNNEL_PCI`.
    Pcie,
    /// `TB_TUNNEL_USB3`.
    Usb3,
    /// `TB_TUNNEL_DP`.
    Dp,
}

/// What a DisplayPort tunnel knows beyond its paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DpState {
    /// The bandwidth available when it was set up, `(up, down)` Mb/s
    /// (`max_up`/`max_down`); 0 is "no limit", as in Linux.
    pub max: (u32, u32),
    /// The DP IN's bandwidth group (`in->group->index`), 1..=7, or 0.
    pub group: u8,
    /// The CM ID written to the DP IN (`tb->index`).
    pub cm_id: u8,
    /// Activated and waiting for the graphics driver to read the DPRX
    /// capabilities until this time (`dprx_timeout`): Linux's
    /// `TB_TUNNEL_ACTIVATING`.
    pub dprx_until: Option<Instant>,
    /// Bandwidth is managed through the allocation mode registers
    /// (`bw_mode`: set by the first allocation).
    pub bw_mode: bool,
}

/// A tunnel (`struct tb_tunnel`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tunnel {
    /// What it carries.
    pub kind: Kind,
    /// The downstream adapter (on the upper router) for PCIe and USB3,
    /// the DP IN for DisplayPort (`src_port`).
    pub src: PortRef,
    /// The upstream adapter (on the lower router), or the DP OUT
    /// (`dst_port`).
    pub dst: PortRef,
    /// PCIe and USB3: downstream and upstream paths ([`PATH_DOWN`],
    /// [`PATH_UP`]); DP: video, AUX out and AUX in ([`DP_VIDEO`],
    /// [`DP_AUX_OUT`], [`DP_AUX_IN`]). Unused slots are empty.
    pub paths: [Path; 3],
    /// Activated and, for DisplayPort, the DPRX read done
    /// (`TB_TUNNEL_ACTIVE`).
    pub active: bool,
    /// USB3 from the host router: the isochronous bandwidth to allocate
    /// upstream and downstream, Mb/s (`allocated_up`/`allocated_down`),
    /// and what the router granted after activation.
    pub allocated: Option<(u32, u32)>,
    /// DisplayPort only.
    pub dp: DpState,
}

/// The path settings of a PCIe or USB3 path (`tb_pci_init_path()`,
/// `tb_usb3_init_path()`), and a DP AUX path (`tb_dp_init_aux_path()`):
/// egress flow control at the source and inside, ingress everywhere, no
/// shared buffering.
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

/// A DP video path (`tb_dp_init_video_path()`): no flow control at all.
const VIDEO_PARAMS: PathParams = PathParams {
    priority: TB_DP_VIDEO_PRIORITY,
    weight: TB_DP_VIDEO_WEIGHT,
    drop_packages: false,
    ingress_fc: HopMask::NONE,
    egress_fc: HopMask::NONE,
    ingress_shared_buffer: HopMask::NONE,
    egress_shared_buffer: HopMask::NONE,
    clear_fc: false,
};

impl Tunnel {
    fn new(kind: Kind, src: PortRef, dst: PortRef, paths: &[Path; 3]) -> Self {
        Self {
            kind,
            src,
            dst,
            paths: *paths,
            active: false,
            allocated: None,
            dp: DpState::default(),
        }
    }

    /// How many paths the kind has.
    #[must_use]
    pub const fn npaths(&self) -> usize {
        match self.kind {
            Kind::Dp => 3,
            Kind::Pcie | Kind::Usb3 => 2,
        }
    }

    /// Activated, or a DP tunnel waiting for its DPRX read
    /// (`tb_tunnel_is_activated()`).
    #[must_use]
    pub const fn is_activated(&self) -> bool {
        self.active || self.dp.dprx_until.is_some()
    }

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
        let mut paths = [Path::EMPTY; 3];
        paths[PATH_DOWN] = Path::alloc(topo, down, TB_PCI_HOPID, up, TB_PCI_HOPID, 0)?;
        match Path::alloc(topo, up, TB_PCI_HOPID, down, TB_PCI_HOPID, 0) {
            Ok(p) => paths[PATH_UP] = p,
            Err(e) => {
                paths[PATH_DOWN].free(topo);
                return Err(e);
            }
        }
        let mut t = Self::new(Kind::Pcie, down, up, &paths);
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
        let mut paths = [Path::EMPTY; 3];
        paths[PATH_DOWN] = Path::alloc(topo, down, TB_USB3_HOPID, up, TB_USB3_HOPID, 0)?;
        match Path::alloc(topo, up, TB_USB3_HOPID, down, TB_USB3_HOPID, 0) {
            Ok(p) => paths[PATH_UP] = p,
            Err(e) => {
                paths[PATH_DOWN].free(topo);
                return Err(e);
            }
        }
        let mut t = Self::new(Kind::Usb3, down, up, &paths);
        t.allocated = bandwidth;
        for path in &mut t.paths[..2] {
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

    /// Allocate a DisplayPort tunnel from DP IN `input` to DP OUT `output`
    /// (`tb_tunnel_alloc_dp()`): the video path (HopID 9) and the AUX path
    /// out (HopID 8), and the AUX path back. Across dual links that are not
    /// bonded the paths take lane `link_nr`. `max` is the `(up, down)`
    /// bandwidth available for it (0: no limit).
    ///
    /// Video hops carry non-flow-controlled credits: with credit
    /// allocation, `baMinDPmain` (`Fault::NoCredits` if the lane adapter's
    /// NFC buffers already hold every DP stream it can carry), else
    /// `min(total - 2, 12)`. AUX hops get `baMinDPaux` initial credits with
    /// credit allocation, else 1. On USB4 v2 routers lane-to-lane hops
    /// carry power-management packets.
    #[allow(clippy::too_many_arguments)]
    pub fn alloc_dp<const R: usize, const P: usize>(
        topo: &mut Topology<R, P>,
        allowed: Allowed,
        input: PortRef,
        output: PortRef,
        link_nr: u8,
        max: (u32, u32),
        group: u8,
        cm_id: u8,
    ) -> Result<Self> {
        let pm = topo
            .get(input.router)
            .is_some_and(|r| r.header.usb4_version() >= 2);
        let mut paths = [Path::EMPTY; 3];
        let specs = [
            (input, TB_DP_VIDEO_HOPID, output),
            (input, TB_DP_AUX_HOPID, output),
            (output, TB_DP_AUX_HOPID, input),
        ];
        for (i, (from, hop, to)) in specs.into_iter().enumerate() {
            match Path::alloc(topo, from, hop, to, hop, link_nr) {
                Ok(p) => paths[i] = p,
                Err(e) => {
                    for p in &mut paths[..i] {
                        p.free(topo);
                    }
                    return Err(e);
                }
            }
        }
        let mut t = Self::new(Kind::Dp, input, output, &paths);
        t.dp = DpState {
            max,
            group,
            cm_id,
            dprx_until: None,
            bw_mode: false,
        };
        t.paths[DP_VIDEO].params = VIDEO_PARAMS;
        t.paths[DP_AUX_OUT].params = protocol_params(TB_DP_AUX_PRIORITY, TB_DP_AUX_WEIGHT);
        t.paths[DP_AUX_IN].params = protocol_params(TB_DP_AUX_PRIORITY, TB_DP_AUX_WEIGHT);
        for i in 0..3 {
            for h in 0..t.paths[i].hops().len() {
                let hop = t.paths[i].hops()[h];
                let Some(r) = topo.get(hop.in_port.router) else {
                    continue;
                };
                let Some(port) = r.port(hop.in_port.port) else {
                    continue;
                };
                let lane = port.is_lane();
                let alloc = lane && r.credits.allocation;
                let out_lane = topo
                    .port(hop.out_port)
                    .is_some_and(crate::topology::Port::is_lane);
                let pm_support = pm && lane && out_lane && r.header.usb4_version() >= 2;
                let ph = &mut t.paths[i].hops_mut()[h];
                ph.pm_support = pm_support;
                if i == DP_VIDEO {
                    if alloc {
                        // tb_dp_init_video_credits(): the NFC buffers in use
                        // say how many DP streams already cross the adapter.
                        let (_, max_streams) = available_credits(
                            port.total_credits,
                            port.ctl_credits,
                            &r.credits,
                            allowed,
                        );
                        let nfc = AdpCs4(port.header.nfc_credits).get(AdpCs4::NFC_BUFFERS) as u16;
                        let main = r.credits.min_dp_main;
                        if main != 0 && nfc / main > max_streams {
                            let route = r.route;
                            t.free(topo);
                            return Err(Fault::NoCredits {
                                route,
                                port: hop.in_port.port,
                            }
                            .into());
                        }
                        ph.nfc_credits = main;
                    } else {
                        ph.nfc_credits = port.total_credits.saturating_sub(2).min(12);
                    }
                } else {
                    ph.initial_credits = if alloc {
                        r.credits.min_dp_aux.min(127) as u8
                    } else {
                        1
                    };
                }
            }
        }
        Ok(t)
    }

    /// The paths in use.
    #[must_use]
    pub fn paths(&self) -> &[Path] {
        &self.paths[..self.npaths()]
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
        self.paths().iter().any(|p| p.is_invalid(topo))
    }

    /// Does the tunnel use adapter `port` (`tb_tunnel_port_on_path()`)?
    #[must_use]
    pub fn uses(&self, port: PortRef) -> bool {
        self.paths().iter().any(|p| p.uses(port))
    }

    /// Does the tunnel run from a shallower router to a deeper one
    /// (`tb_tunnel_direction_downstream()`)?
    #[must_use]
    pub fn downstream<const R: usize, const P: usize>(&self, topo: &Topology<R, P>) -> bool {
        direction_downstream(topo, self.src, self.dst)
    }
}

/// `tb_port_path_direction_downstream()`: is `src` nearer the host than `dst`?
#[must_use]
pub fn direction_downstream<const R: usize, const P: usize>(
    topo: &Topology<R, P>,
    src: PortRef,
    dst: PortRef,
) -> bool {
    let d = |p: PortRef| topo.get(p.router).map_or(0, crate::topology::Router::depth);
    d(src) < d(dst)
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

/// `usb4_usb3_port_write_allocated_bandwidth()`: the smallest scale at
/// which both directions fit, then `ADP_USB3_CS_2.AUBW/ADBW`.
async fn usb3_write_allocated<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    route: Route,
    port: u8,
    cap: u16,
    up: u32,
    down: u32,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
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
    let mut v = [0u32];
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
    .await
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

/// `usb4_usb3_port_release_bandwidth()`: under the CM request handshake,
/// set the host USB3 downstream adapter's allocation to what is consumed
/// (at least 900 Mb/s each way, which xHCI keeps). Returns the new
/// allocation.
pub async fn usb3_release_bandwidth<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    timeouts: &Timeouts,
    topo: &Topology<R, P>,
    at: PortRef,
) -> Result<(u32, u32)>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (route, cap, _) = adapter(topo, at, &[AdapterType::Usb3Down])?;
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
        let up = usb3_bw_to_mbps(consumed.get(AdpUsb3Cs1::CUBW), scale).max(900);
        let down = usb3_bw_to_mbps(consumed.get(AdpUsb3Cs1::CDBW), scale).max(900);
        usb3_write_allocated(hal, ctl, route, port, cap, up, down).await?;
        Ok::<_, Error>((up, down))
    }
    .await;
    let clear = usb3_cm_request(hal, ctl, timeouts, route, port, cap, false).await;
    match (done, clear) {
        (Err(e), _) | (Ok(_), Err(e)) => Err(e),
        (Ok(v), Ok(())) => Ok(v),
    }
}

/// Bring a tunnel up (`tb_tunnel_activate()`): any activated path torn
/// down first; `pre_activate` (PCIe: both adapters' LTSSM in Detect; USB3
/// from the host: the bandwidth allocation; DP: the capability exchange
/// and, on a USB4 DP IN that supports it, bandwidth allocation mode);
/// every path; then the adapters (PCIe: extended encapsulation, upstream
/// then downstream adapter enabled; USB3: downstream then upstream; DP:
/// the HopIDs on pre-USB4 adapters, DP IN then DP OUT enabled). A DP
/// tunnel is then waiting for its DPRX read ([`DpState::dprx_until`]),
/// not yet active: [`dprx`] says when it is. On a failure after the paths
/// the tunnel is torn down again.
pub async fn activate<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    topo: &mut Topology<R, P>,
    tunnel: &mut Tunnel,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let n = tunnel.npaths();
    for p in &mut tunnel.paths[..n] {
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
        Kind::Dp => dp_pre_activate(hal, ctl, t, topo, tunnel).await?,
    }
    for i in 0..n {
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
            Kind::Dp => dp_activate(hal, ctl, topo, tunnel).await,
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
    if tunnel.kind == Kind::Dp {
        // tb_dp_dprx_start(): -EINPROGRESS.
        tunnel.dp.dprx_until = Some(hal.now() + t.dprx);
    } else {
        tunnel.active = true;
    }
    Ok(())
}

/// Take a tunnel down (`tb_tunnel_deactivate()`): the adapters
/// (`activate(false)`: PCIe downstream adapter, then upstream, which may
/// be unplugged; USB3 likewise; DP: the DPRX wait cancelled, HPD cleared
/// on the DP IN, its HopIDs zeroed and both adapters disabled), then every
/// activated path, then (DP) bandwidth allocation mode switched off on the
/// DP IN. Failures are what Linux ignores; a vanished NHI is returned.
pub async fn deactivate<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    topo: &mut Topology<R, P>,
    tunnel: &mut Tunnel,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let live = |topo: &Topology<R, P>, p: PortRef| topo.get(p.router).is_some_and(|r| !r.unplugged);
    let route_of =
        |topo: &Topology<R, P>, p: PortRef| topo.get(p.router).map_or(Route::ROOT, |r| r.route);
    if tunnel.kind == Kind::Dp {
        // tb_dp_activate(tunnel, false): the DPRX wait stopped, HPD
        // cleared and HopIDs zeroed on the DP IN, the DP OUT's HopIDs
        // zeroed, then DP IN and DP OUT disabled. Each step's failure is
        // what Linux ignores (it stops at a failed disable; this goes on).
        tunnel.dp.dprx_until = None;
        let ends = [(tunnel.src, true), (tunnel.dst, false)];
        for step in 0..3 {
            for (p, input) in ends {
                if !live(topo, p) || (step == 0 && !input) {
                    continue;
                }
                let r = async {
                    let a = DpPort::at(topo, p)?;
                    match step {
                        0 => a.hpd_clear(hal, ctl).await,
                        1 => a.set_hops(hal, ctl, 0, 0, 0).await,
                        _ => a.enable(hal, ctl, false).await,
                    }
                }
                .await;
                let route = route_of(topo, p);
                tolerate(
                    hal,
                    Wait::Teardown {
                        route,
                        port: p.port,
                    },
                    r,
                )?;
            }
        }
    } else {
        for p in [tunnel.src, tunnel.dst] {
            if !live(topo, p) {
                continue;
            }
            let r = match tunnel.kind {
                Kind::Pcie => pci_port_enable(hal, ctl, topo, p, false).await,
                _ => usb3_port_enable(hal, ctl, topo, p, false).await,
            };
            let route = route_of(topo, p);
            tolerate(
                hal,
                Wait::Teardown {
                    route,
                    port: p.port,
                },
                r,
            )?;
        }
    }
    if tunnel.kind == Kind::Pcie && live(topo, tunnel.src) && live(topo, tunnel.dst) {
        let r = pci_ext_encapsulation(hal, ctl, topo, tunnel, false).await;
        let route = route_of(topo, tunnel.src);
        tolerate(
            hal,
            Wait::Teardown {
                route,
                port: tunnel.src.port,
            },
            r,
        )?;
    }
    let n = tunnel.npaths();
    for p in &mut tunnel.paths[..n] {
        if p.activated {
            path::deactivate(hal, ctl, t, topo, p).await?;
        }
    }
    if tunnel.kind == Kind::Dp && live(topo, tunnel.src) {
        // tb_dp_post_deactivate()
        let r = async {
            let input = DpPort::at(topo, tunnel.src)?;
            if input.bw_mode_supported(hal, ctl).await? && input.bw_mode_enabled(hal, ctl).await? {
                input.set_cmms(hal, ctl, false).await?;
            }
            Ok(())
        }
        .await;
        let route = route_of(topo, tunnel.src);
        tolerate(
            hal,
            Wait::Teardown {
                route,
                port: tunnel.src.port,
            },
            r,
        )?;
    }
    tunnel.active = false;
    tunnel.dp.bw_mode = false;
    Ok(())
}

/// `tb_dp_pre_activate()`: the capability exchange, then on a USB4 DP IN
/// with bandwidth allocation mode, the CM ID and the mode enabled.
async fn dp_pre_activate<H, M, D, const R: usize, const P: usize>(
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
    let input = DpPort::at(topo, tunnel.src)?;
    let output = DpPort::at(topo, tunnel.dst)?;
    let downstream = tunnel.downstream(topo);
    let out_device = topo
        .get(tunnel.dst.router)
        .is_some_and(|r| !r.route.is_root());
    xchg_caps(
        hal, ctl, t, &input, &output, &tunnel.dp, downstream, out_device,
    )
    .await?;
    if !input.usb4 || !input.bw_mode_supported(hal, ctl).await? {
        return Ok(());
    }
    input.set_cm_id(hal, ctl, tunnel.dp.cm_id).await?;
    bw_mode_enable(hal, ctl, t, &input, &output, &tunnel.dp, downstream).await
}

/// `tb_dp_xchg_caps()`: between Thunderbolt 2 and later routers, the CM
/// handshake (both ends USB4 or Titan Ridge), then the DP IN's local
/// capabilities copied to the DP OUT's remote ones and the DP OUT's
/// (reduced to the bandwidth the tunnel may use, and with LTTPR off
/// behind a Titan Ridge device) to the DP IN's.
#[allow(clippy::too_many_arguments)]
async fn xchg_caps<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    input: &DpPort,
    output: &DpPort,
    dp: &DpState,
    downstream: bool,
    out_device: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if input.generation < 2 || output.generation < 2 {
        return Ok(());
    }
    if input.is_usb4_like() && output.is_usb4_like() {
        output.cm_handshake(hal, ctl, t).await?;
    }
    let in_cap = input.local_cap(hal, ctl).await?;
    let mut out_cap = output.local_cap(hal, ctl).await?;
    output.set_remote_cap(hal, ctl, in_cap).await?;
    let (in_rate, in_lanes) = (cap_rate(in_cap), cap_lanes(in_cap));
    let (out_rate, out_lanes) = (cap_rate(out_cap), cap_lanes(out_cap));
    let bw = bandwidth(out_rate, out_lanes);
    let max_bw = if downstream { dp.max.1 } else { dp.max.0 };
    if max_bw != 0 && bw > max_bw {
        let (rate, lanes) = wdp::reduce_bandwidth(max_bw, in_rate, in_lanes, out_rate, out_lanes)
            .ok_or(Fault::NoBandwidth {
            route: input.route,
            port: input.port,
        })?;
        out_cap = wdp::cap_set_lanes(wdp::cap_set_rate(out_cap, rate), lanes);
    }
    if out_device && output.titan_ridge {
        out_cap = out_cap.with(DpCap::LTTPR_NS, 1);
    }
    input.set_remote_cap(hal, ctl, out_cap).await
}

/// `tb_dp_bandwidth_alloc_mode_enable()`: the CM supports the mode, the
/// group, the non-reduced rate and lanes (the lower of both ends), the
/// granularity that fits the largest (UHBR) bandwidth, the estimate (the
/// tunnel's maximum), and an initial allocation of 0.
async fn bw_mode_enable<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    input: &DpPort,
    output: &DpPort,
    dp: &DpState,
    downstream: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    input.set_cmms(hal, ctl, true).await?;
    input.set_group_id(hal, ctl, dp.group).await?;
    let in_cap = input.local_cap(hal, ctl).await?;
    let out_cap = output.local_cap(hal, ctl).await?;
    let rate = cap_rate(in_cap).min(cap_rate(out_cap));
    let lanes = cap_lanes(in_cap).min(cap_lanes(out_cap));
    input.set_nrd(hal, ctl, rate, lanes).await?;
    let rate = cap_rate_ext(in_cap).min(cap_rate_ext(out_cap));
    let g = wdp::granularity_for(bandwidth(rate, lanes));
    input.set_granularity(hal, ctl, g).await?;
    let estimated = if downstream { dp.max.1 } else { dp.max.0 };
    input.set_estimated(hal, ctl, estimated).await?;
    input.allocate(hal, ctl, t, 0).await
}

/// `tb_dp_activate(tunnel, true)` up to the DPRX start: the HopIDs on
/// both adapters (pre-USB4 only), then DP IN and DP OUT enabled.
async fn dp_activate<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    tunnel: &Tunnel,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let input = DpPort::at(topo, tunnel.src)?;
    let output = DpPort::at(topo, tunnel.dst)?;
    let video = tunnel.paths[DP_VIDEO].hops();
    let aux_out = tunnel.paths[DP_AUX_OUT].hops();
    let aux_in = tunnel.paths[DP_AUX_IN].hops();
    let (Some(v0), Some(vl), Some(o0), Some(ol), Some(i0), Some(il)) = (
        video.first(),
        video.last(),
        aux_out.first(),
        aux_out.last(),
        aux_in.first(),
        aux_in.last(),
    ) else {
        return Err(Invalid::NoPath.into());
    };
    input
        .set_hops(hal, ctl, v0.in_hop, o0.in_hop, il.next_hop)
        .await?;
    output
        .set_hops(hal, ctl, vl.next_hop, i0.in_hop, ol.next_hop)
        .await?;
    input.enable(hal, ctl, true).await?;
    output.enable(hal, ctl, true).await
}

/// Where a DP tunnel's DPRX read stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dprx {
    /// Done (or a pre-USB4 DP IN, which has nothing to wait for): the
    /// tunnel is active.
    Done,
    /// Not yet; look again after [`Timeouts::dprx_poll`].
    Pending,
    /// Not done by the deadline: "not active, tearing down".
    TimedOut,
}

/// One look at a DP tunnel waiting for its DPRX read (`tb_dp_dprx_work()`,
/// `tb_dp_wait_dprx()`): `DP_COMMON_CAP.DPRX_DONE` of a USB4 (or Titan
/// Ridge) DP IN. Marks the tunnel active when done. Linux polls for 25 ms
/// per look and looks every 50 ms; here each call reads once and the
/// caller paces the looks.
pub async fn dprx<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    topo: &Topology<R, P>,
    tunnel: &mut Tunnel,
) -> Result<Dprx>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let Some(until) = tunnel.dp.dprx_until else {
        return Ok(if tunnel.active {
            Dprx::Done
        } else {
            Dprx::TimedOut
        });
    };
    let input = DpPort::at(topo, tunnel.src)?;
    let done = !input.is_usb4_like() || input.common_cap(hal, ctl).await?.is_set(DpCap::DPRX_DONE);
    if done {
        tunnel.dp.dprx_until = None;
        tunnel.active = true;
        return Ok(Dprx::Done);
    }
    if hal.now() >= until {
        tunnel.dp.dprx_until = None;
        hw::ignore(
            hal,
            Wait::Dprx {
                route: input.route,
                port: input.port,
            },
            Err::<(), _>(Error::Timeout {
                waiting_for: Wait::Dprx {
                    route: input.route,
                    port: input.port,
                },
                timeout: hw::Timeout::new(t.dprx),
            }),
        );
        return Ok(Dprx::TimedOut);
    }
    Ok(Dprx::Pending)
}

/// What a DP tunnel consumes, `(up, down)` Mb/s (`tb_dp_consumed_bandwidth()`):
/// on a USB4-like DP IN, before the DPRX read what was reserved
/// (`DP_REMOTE_CAP`), after it the allocation (bandwidth allocation mode)
/// or `DP_COMMON_CAP`; on Thunderbolt 2 and 3 `DP_REMOTE_CAP`; nothing on
/// Thunderbolt 1, or for a tunnel not activated.
pub async fn dp_consumed<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    tunnel: &Tunnel,
) -> Result<(u32, u32)>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if tunnel.kind != Kind::Dp || !tunnel.is_activated() {
        return Ok((0, 0));
    }
    let input = DpPort::at(topo, tunnel.src)?;
    let cap = if input.is_usb4_like() {
        let common = input.common_cap(hal, ctl).await?;
        if !common.is_set(DpCap::DPRX_DONE) {
            input.remote_cap(hal, ctl).await?
        } else if tunnel.dp.bw_mode && input.bw_mode_enabled(hal, ctl).await? {
            let bw = dp_allocated_bw(hal, ctl, &input).await?;
            return Ok(split(tunnel.downstream(topo), bw));
        } else {
            common
        }
    } else if input.generation >= 2 {
        input.remote_cap(hal, ctl).await?
    } else {
        return Ok((0, 0));
    };
    Ok(split(
        tunnel.downstream(topo),
        bandwidth(cap_rate(cap), cap_lanes(cap)),
    ))
}

/// `(0, bw)` downstream, `(bw, 0)` upstream.
#[must_use]
pub const fn split(downstream: bool, bw: u32) -> (u32, u32) {
    if downstream { (0, bw) } else { (bw, 0) }
}

/// The maximum bandwidth of a DP tunnel in allocation mode
/// (`tb_dp_bandwidth_mode_maximum_bandwidth()`): `DP_LOCAL_CAP` of the
/// DP IN (updated to the lowest AUX-read parameters), with the UHBR
/// rates, and that rounded up to the granularity.
pub async fn dp_max_bw<H, M, D>(hal: &H, ctl: &mut Ctl<M, D>, input: &DpPort) -> Result<(u32, u32)>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let cap = input.local_cap(hal, ctl).await?;
    let max = bandwidth(cap_rate_ext(cap), cap_lanes(cap));
    let g = input.granularity(hal, ctl).await?;
    Ok((max, wdp::round_up(max, g)))
}

/// `usb4_dp_port_allocated_bandwidth()` corrected as
/// `tb_dp_allocated_bandwidth()` does: an allocation at the rounded-up
/// maximum is the maximum.
pub async fn dp_allocated_bw<H, M, D>(hal: &H, ctl: &mut Ctl<M, D>, input: &DpPort) -> Result<u32>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let allocated = input.allocated(hal, ctl).await?;
    let (max, rounded) = dp_max_bw(hal, ctl, input).await?;
    Ok(if allocated == rounded { max } else { allocated })
}
