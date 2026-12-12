//! Paths (Linux `path.c`): a unidirectional route for one protocol
//! through the domain, as one path-table entry ([`Hop`]) per router it
//! crosses.
//!
//! [`Path::alloc`] is `tb_path_alloc()` over the [`Topology`]: walk the
//! adapters from source to destination, take an input HopID on every
//! adapter a hop enters and an output HopID on every adapter it leaves
//! (the destination's fixed, the rest the lowest free), and record them.
//! [`activate`] programs the entries (`tb_path_activate()`); [`deactivate`]
//! clears them and waits for each to drain (`tb_path_deactivate()`).
//! [`Path::free`] gives the HopIDs back.

use hw::{Diag, DmaBuffer, Hal, Mmio, log};

use crate::ctl::Ctl;
use crate::ctrl::Timeouts;
use crate::error::{Error, Invalid, Result, Wait};
use crate::topology::{PortRef, TB_PATH_MAX_HOPS, Topology};
use crate::wire::config::{ADP_CS_4, AdpCs4, HOP_DWORDS, Hop};
use crate::wire::ctl::Space;
use crate::wire::route::Route;

/// `enum tb_path_port`: which hops of a path a flow-control setting
/// applies to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HopMask(u8);

impl HopMask {
    /// `TB_PATH_NONE`.
    pub const NONE: Self = Self(0);
    /// `TB_PATH_SOURCE`: the first hop.
    pub const SOURCE: Self = Self(1);
    /// `TB_PATH_INTERNAL`: every hop but the first and last.
    pub const INTERNAL: Self = Self(2);
    /// `TB_PATH_DESTINATION`: the last hop.
    pub const DESTINATION: Self = Self(4);
    /// `TB_PATH_ALL`.
    pub const ALL: Self = Self(7);

    /// Union.
    #[must_use]
    pub const fn or(self, o: Self) -> Self {
        Self(self.0 | o.0)
    }

    /// Does the mask include any of `o`?
    #[must_use]
    pub const fn has(self, o: Self) -> bool {
        self.0 & o.0 != 0
    }
}

/// The per-path settings every hop gets (`struct tb_path` fields).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PathParams {
    /// Priority (3 bits).
    pub priority: u8,
    /// Weight (4 bits).
    pub weight: u8,
    /// Drop packets.
    pub drop_packages: bool,
    /// Where ingress flow control is on.
    pub ingress_fc: HopMask,
    /// Where egress flow control is on.
    pub egress_fc: HopMask,
    /// Where ingress shared buffering is on.
    pub ingress_shared_buffer: HopMask,
    /// Where egress shared buffering is on.
    pub egress_shared_buffer: HopMask,
    /// Clear flow control when deactivating (`clear_fc`, DMA paths).
    pub clear_fc: bool,
}

/// One hop (`struct tb_path_hop`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PathHop {
    /// Where the hop enters a router.
    pub in_port: PortRef,
    /// Its HopID there (the path-table index).
    pub in_hop: u16,
    /// Where it leaves the router.
    pub out_port: PortRef,
    /// The HopID on the next router.
    pub next_hop: u16,
    /// Initial credits.
    pub initial_credits: u8,
    /// Non-flow-controlled credits added to the input adapter while the
    /// path is active (`nfc_credits`, DisplayPort video).
    pub nfc_credits: u16,
    /// Power-management packets (`pm_support`).
    pub pm_support: bool,
}

const NO_HOP: PathHop = PathHop {
    in_port: PortRef::new(0, 0),
    in_hop: 0,
    out_port: PortRef::new(0, 0),
    next_hop: 0,
    initial_credits: 0,
    nfc_credits: 0,
    pm_support: false,
};

/// A path (`struct tb_path`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Path {
    hops: [PathHop; TB_PATH_MAX_HOPS],
    len: u8,
    /// Settings.
    pub params: PathParams,
    /// Programmed into the routers.
    pub activated: bool,
}

impl Path {
    /// An empty path (nothing allocated).
    pub const EMPTY: Self = Self {
        hops: [NO_HOP; TB_PATH_MAX_HOPS],
        len: 0,
        params: PathParams {
            priority: 0,
            weight: 0,
            drop_packages: false,
            ingress_fc: HopMask::NONE,
            egress_fc: HopMask::NONE,
            ingress_shared_buffer: HopMask::NONE,
            egress_shared_buffer: HopMask::NONE,
            clear_fc: false,
        },
        activated: false,
    };

    /// The hops.
    #[must_use]
    pub fn hops(&self) -> &[PathHop] {
        &self.hops[..self.len as usize]
    }

    /// The hops, mutably (to set credits).
    pub fn hops_mut(&mut self) -> &mut [PathHop] {
        &mut self.hops[..self.len as usize]
    }

    /// `tb_path_alloc()` from `src` (input HopID `src_hop`) to `dst`
    /// (output HopID `dst_hop`): every adapter on the way gets its HopIDs.
    /// Across a dual link that is not bonded the path takes lane
    /// `link_nr` (0 primary, 1 secondary); a bonded link always uses its
    /// primary lane. On failure nothing stays allocated.
    pub fn alloc<const R: usize, const P: usize>(
        topo: &mut Topology<R, P>,
        src: PortRef,
        src_hop: u16,
        dst: PortRef,
        dst_hop: u16,
        link_nr: u8,
    ) -> Result<Self> {
        let mut ports = [PortRef::new(0, 0); 2 * TB_PATH_MAX_HOPS];
        let n = topo
            .ports_on_path(src, dst, &mut ports)
            .ok_or(Invalid::NoPath)?;
        if n % 2 != 0 || n / 2 > TB_PATH_MAX_HOPS {
            return Err(Invalid::NoPath.into());
        }
        let mut path = Self::EMPTY;
        let mut in_hop = src_hop;
        for i in 0..n / 2 {
            let (in_port, out_port) = lanes(topo, ports[2 * i], ports[2 * i + 1], link_nr);
            let got = topo
                .port_mut(in_port)
                .and_then(|p| p.alloc_hopid(true, in_hop, Some(in_hop)));
            let Some(h) = got else {
                path.free(topo);
                return Err(no_hopid(topo, in_port));
            };
            // Record the input now so a failure below releases it.
            path.hops[i] = PathHop {
                in_port,
                in_hop: h,
                out_port: in_port,
                next_hop: u16::MAX,
                initial_credits: 0,
                nfc_credits: 0,
                pm_support: false,
            };
            path.len = (i + 1) as u8;
            let out = if i == n / 2 - 1 {
                topo.port_mut(out_port)
                    .and_then(|p| p.alloc_hopid(false, dst_hop, Some(dst_hop)))
            } else {
                topo.port_mut(out_port)
                    .and_then(|p| p.alloc_hopid(false, 0, None))
            };
            let Some(o) = out else {
                path.free(topo);
                return Err(no_hopid(topo, out_port));
            };
            path.hops[i].out_port = out_port;
            path.hops[i].next_hop = o;
            in_hop = o;
        }
        Ok(path)
    }

    /// Give every HopID back (`tb_path_free()`).
    pub fn free<const R: usize, const P: usize>(&mut self, topo: &mut Topology<R, P>) {
        for h in self.hops() {
            if let Some(p) = topo.port_mut(h.in_port) {
                p.release_hopid(true, h.in_hop);
            }
            if h.next_hop != u16::MAX
                && let Some(p) = topo.port_mut(h.out_port)
            {
                p.release_hopid(false, h.next_hop);
            }
        }
        self.len = 0;
    }

    /// Does the path cross a router that is gone (`tb_path_is_invalid()`)?
    #[must_use]
    pub fn is_invalid<const R: usize, const P: usize>(&self, topo: &Topology<R, P>) -> bool {
        self.hops().iter().any(|h| {
            [h.in_port, h.out_port]
                .iter()
                .any(|p| topo.get(p.router).is_none_or(|r| r.unplugged))
        })
    }

    /// Does the path use adapter `port`?
    #[must_use]
    pub fn uses(&self, port: PortRef) -> bool {
        self.hops()
            .iter()
            .any(|h| h.in_port == port || h.out_port == port)
    }
}

/// The lane a hop really enters and leaves by (`tb_path_alloc()`): when
/// the link is not bonded the adapter of lane `link_nr`; from a
/// non-bonded into a bonded link the primary lane.
fn lanes<const R: usize, const P: usize>(
    topo: &Topology<R, P>,
    mut in_port: PortRef,
    mut out_port: PortRef,
    link_nr: u8,
) -> (PortRef, PortRef) {
    let info = |p: PortRef| topo.port(p).map(|x| (x.bonded, x.dual, x.link_nr));
    let in_bonded = if let Some((bonded, Some(dual), nr)) = info(in_port) {
        if !bonded && nr != link_nr {
            in_port = PortRef::new(in_port.router, dual);
        }
        bonded
    } else {
        info(in_port).is_some_and(|(b, _, _)| b)
    };
    if let Some((bonded, Some(dual), nr)) = info(out_port)
        && ((!in_bonded && bonded && nr != 0) || (!bonded && nr != link_nr))
    {
        out_port = PortRef::new(out_port.router, dual);
    }
    (in_port, out_port)
}

fn no_hopid<const R: usize, const P: usize>(topo: &Topology<R, P>, p: PortRef) -> Error {
    let route = topo.get(p.router).map_or(Route::ROOT, |r| r.route);
    Invalid::NoHopId {
        route,
        port: p.port,
    }
    .into()
}

/// Where an adapter is, for a configuration access.
fn locate<const R: usize, const P: usize>(
    topo: &Topology<R, P>,
    p: PortRef,
) -> Result<(Route, bool)> {
    let r = topo.get(p.router).ok_or(Invalid::Router(p.router))?;
    let lane = r.port(p.port).is_some_and(crate::topology::Port::is_lane);
    Ok((r.route, lane && r.is_usb4() || !r.is_usb4()))
}

/// Disable path-table entry `hop` of adapter `port` and wait for it to
/// drain (`__tb_path_deactivate_hop()`); with `clear_fc`, clear its flow
/// control afterwards (ingress only on lane adapters or pre-USB4 routers,
/// where it is not vendor defined). Already disabled: nothing.
#[allow(clippy::too_many_arguments)]
pub async fn deactivate_hop<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    route: Route,
    port: u8,
    hop: u16,
    clear_fc: bool,
    lane_or_legacy: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let mut w = [0u32; HOP_DWORDS];
    ctl.read(hal, route, Space::Hops, port, 2 * hop, &mut w)
        .await?;
    let mut h = Hop::decode(w);
    if !h.enable {
        return Ok(());
    }
    h.enable = false;
    ctl.write(hal, route, Space::Hops, port, 2 * hop, &h.encode())
        .await?;
    let mut paced = hw::wait::Paced::start(hal, Wait::HopDrain { route, port, hop }, t.hop_drain);
    loop {
        ctl.read(hal, route, Space::Hops, port, 2 * hop, &mut w)
            .await?;
        let mut h = Hop::decode(w);
        if !h.pending {
            paced.ready(());
            if clear_fc {
                if lane_or_legacy {
                    h.ingress_fc = false;
                    h.ingress_shared_buffer = false;
                }
                h.egress_fc = false;
                h.egress_shared_buffer = false;
                ctl.write(hal, route, Space::Hops, port, 2 * hop, &h.encode())
                    .await?;
            }
            return Ok(());
        }
        paced.not_yet(w[1]).await?;
    }
}

/// Program every hop of `path` (`tb_path_activate()`): for each hop in
/// order, disable a stale entry first, read the entry ("Needed for USB4
/// routers, read path config space before write"), then write it valid
/// with the path's settings. Ingress flow control, ingress shared
/// buffering and initial credits are programmed only on lane adapters and
/// pre-USB4 routers (vendor defined on USB4 protocol adapters). Before
/// the hops, each hop's non-flow-controlled credits are added to its input
/// adapter, last hop first. On a failure what was written is undone.
pub async fn activate<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    topo: &mut Topology<R, P>,
    path: &mut Path,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if path.activated {
        return Err(Invalid::State.into());
    }
    // Counters (`in_counter_index`) are never used by these paths.
    let n = path.hops().len();
    for i in (0..n).rev() {
        let ph = path.hops()[i];
        if let Err(e) = add_nfc_credits(hal, ctl, topo, ph.in_port, i32::from(ph.nfc_credits)).await
        {
            let d = deallocate_nfc(hal, ctl, topo, path, i + 1).await;
            return Err(if matches!(d, Err(Error::Gone)) {
                Error::Gone
            } else {
                e
            });
        }
    }
    for i in 0..n {
        let ph = path.hops()[i];
        let r = hop_write(hal, ctl, t, &*topo, path, i, ph).await;
        if let Err(e) = r {
            path.activated = true;
            let d = deactivate(hal, ctl, t, topo, path).await;
            if let Err(Error::Gone) = d {
                return Err(Error::Gone);
            }
            return Err(e);
        }
    }
    path.activated = true;
    Ok(())
}

async fn hop_write<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    timeouts: &Timeouts,
    topo: &Topology<R, P>,
    path: &Path,
    index: usize,
    ph: PathHop,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let last = path.hops().len() - 1;
    let (route, lane_or_legacy) = locate(topo, ph.in_port)?;
    let port = ph.in_port.port;
    // "If it is left active deactivate it first"
    deactivate_hop(
        hal,
        ctl,
        timeouts,
        route,
        port,
        ph.in_hop,
        path.params.clear_fc,
        lane_or_legacy,
    )
    .await?;
    let mut w = [0u32; HOP_DWORDS];
    ctl.read(hal, route, Space::Hops, port, 2 * ph.in_hop, &mut w)
        .await?;
    let mut h = Hop::decode(w);
    let out_mask = if index == last {
        HopMask::DESTINATION
    } else {
        HopMask::INTERNAL
    };
    let in_mask = if index == 0 {
        HopMask::SOURCE
    } else {
        HopMask::INTERNAL
    };
    let params = path.params;
    h.next_hop = ph.next_hop;
    h.out_port = ph.out_port.port;
    h.pmps = ph.pm_support;
    h.unknown1 = 0;
    h.enable = true;
    h.weight = params.weight;
    h.unknown2 = 0;
    h.priority = params.priority;
    h.drop_packages = params.drop_packages;
    h.counter = 0x7ff; // in_counter_index -1, masked to 11 bits
    h.counter_enable = false;
    h.egress_fc = params.egress_fc.has(out_mask);
    h.egress_shared_buffer = params.egress_shared_buffer.has(out_mask);
    if lane_or_legacy {
        h.initial_credits = ph.initial_credits;
        h.ingress_fc = params.ingress_fc.has(in_mask);
        h.ingress_shared_buffer = params.ingress_shared_buffer.has(in_mask);
    }
    h.unknown3 = 0;
    ctl.write(hal, route, Space::Hops, port, 2 * ph.in_hop, &h.encode())
        .await
}

/// Clear every hop of `path` and give back its non-flow-controlled
/// credits (`tb_path_deactivate()`). Linux warns about a hop that fails
/// (other than an adapter with no configuration space) and goes on; here
/// each failure is an ignored result, except a vanished NHI, which is
/// returned.
pub async fn deactivate<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    t: &Timeouts,
    topo: &mut Topology<R, P>,
    path: &mut Path,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if !path.activated {
        log!(hal, Warn, "trying to deactivate an inactive path");
        return Ok(());
    }
    for i in 0..path.hops().len() {
        let ph = path.hops()[i];
        let Ok((route, lane_or_legacy)) = locate(&*topo, ph.in_port) else {
            continue;
        };
        let port = ph.in_port.port;
        let r = deactivate_hop(
            hal,
            ctl,
            t,
            route,
            port,
            ph.in_hop,
            path.params.clear_fc,
            lane_or_legacy,
        )
        .await;
        tolerate(hal, Wait::Teardown { route, port }, r)?;
    }
    deallocate_nfc(hal, ctl, topo, path, 0).await?;
    path.activated = false;
    Ok(())
}

/// `tb_port_add_nfc_credits()`: add `credits` (negative: remove, never
/// below zero) to the NFC buffers of adapter `p` in `ADP_CS_4`, and to
/// the cached header. Nothing for 0, an unplugged router, or a USB4
/// protocol adapter (USB4 programs NFC buffers on lane adapters only).
async fn add_nfc_credits<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &mut Topology<R, P>,
    p: PortRef,
    credits: i32,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let Some(r) = topo.get(p.router) else {
        return Ok(());
    };
    let Some(port) = r.port(p.port) else {
        return Ok(());
    };
    if credits == 0 || r.unplugged || (r.is_usb4() && !port.is_lane()) {
        return Ok(());
    }
    let route = r.route;
    let cs4 = AdpCs4(port.header.nfc_credits);
    let nfc = i64::from(cs4.get(AdpCs4::NFC_BUFFERS));
    let next = u32::try_from((nfc + i64::from(credits).max(-nfc)).clamp(0, 0x3ff)).unwrap_or(0);
    let w = cs4.with(AdpCs4::NFC_BUFFERS, next).raw();
    if let Some(port) = topo.port_mut(p) {
        port.header.nfc_credits = w;
    }
    ctl.write(hal, route, Space::Port, p.port, ADP_CS_4, &[w])
        .await
}

/// `__tb_path_deallocate_nfc()` from hop `first` on: each failure is what
/// Linux warns about, except a vanished NHI.
async fn deallocate_nfc<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &mut Topology<R, P>,
    path: &Path,
    first: usize,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    for h in path.hops().iter().skip(first) {
        let r = add_nfc_credits(hal, ctl, topo, h.in_port, -i32::from(h.nfc_credits)).await;
        let route = topo.get(h.in_port.router).map_or(Route::ROOT, |r| r.route);
        tolerate(
            hal,
            Wait::Teardown {
                route,
                port: h.in_port.port,
            },
            r,
        )?;
    }
    Ok(())
}

/// A result Linux only warns about: ignored (an `Event::Ignored`), unless
/// the NHI itself is gone.
pub(crate) fn tolerate<H: Diag + ?Sized>(hal: &H, what: Wait, r: Result<()>) -> Result<()> {
    match r {
        Err(Error::Gone) => Err(Error::Gone),
        r => {
            hw::ignore(hal, what, r);
            Ok(())
        }
    }
}
