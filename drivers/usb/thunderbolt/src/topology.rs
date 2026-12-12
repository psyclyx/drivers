//! The domain's routers and adapters as plain data (Linux `struct
//! tb_switch`, `struct tb_port`), and the pure walks over them: which
//! adapters a path crosses (`tb_next_port_on_path()`), HopID allocation
//! (`tb_port_alloc_hopid()`), dual-link pairing.
//!
//! Routers live in a fixed table the caller sizes (`R` routers of up to
//! `P` adapters each); a [`RouterId`] is an index into it and a
//! [`PortRef`] names one adapter. Links are stored on both ends
//! ([`Port::remote`]), as Linux stores `port->remote`.

use hw::TagSet;

use crate::wire::config::{AdapterHeader, AdapterType, RouterHeader};
use crate::wire::route::Route;
use crate::wire::usb4::Credits;

/// Index of a router in the [`Topology`].
pub type RouterId = u8;

/// One adapter of one router.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PortRef {
    /// The router.
    pub router: RouterId,
    /// The adapter number.
    pub port: u8,
}

impl PortRef {
    /// An adapter.
    #[must_use]
    pub const fn new(router: RouterId, port: u8) -> Self {
        Self { router, port }
    }
}

/// First HopID a non-NHI adapter may allocate (`TB_PATH_MIN_HOPID`):
/// 0..7 are reserved.
pub const TB_PATH_MIN_HOPID: u16 = 8;
/// Most hops a path may have (`TB_PATH_MAX_HOPS`).
pub const TB_PATH_MAX_HOPS: usize = 7 * 2;
/// HopIDs this driver tracks per adapter (`ida` ranges in Linux): 0..63.
pub const MAX_TRACKED_HOPID: u16 = 63;

/// One adapter (`struct tb_port`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Port {
    /// Adapter number.
    pub number: u8,
    /// Its configuration header (`port->config`); default for adapter 0
    /// (the control adapter has no configuration space) and disabled ones.
    pub header: AdapterHeader,
    /// Type.
    pub kind: AdapterType,
    /// No configuration space (`port->disabled`: the router answered
    /// `INVALID_CONFIG_SPACE`).
    pub disabled: bool,
    /// Offset of the lane adapter (PHY) capability, or 0.
    pub cap_phy: u16,
    /// Offset of the USB4 port capability, or 0.
    pub cap_usb4: u16,
    /// Offset of the protocol adapter capability, or 0.
    pub cap_adap: u16,
    /// Credits the control path uses (`ctl_credits`).
    pub ctl_credits: u16,
    /// Total buffers (`ADP_CS_4_TOTAL_BUFFERS`).
    pub total_credits: u16,
    /// The other lane of the same USB4 port (`dual_link_port`).
    pub dual: Option<u8>,
    /// 0 for the primary lane, 1 for the secondary (`link_nr`).
    pub link_nr: u8,
    /// The two lanes are bonded (`bonded`).
    pub bonded: bool,
    /// Offset of the time management (`TB_PORT_CAP_TIME1`) capability of a
    /// lane adapter, or 0 (`cap_tmu`).
    pub cap_tmu: u16,
    /// A DisplayPort adapter the connection manager may tunnel from or to
    /// (on Linux's `dp_resources` list).
    pub dp_resource: bool,
    /// The bandwidth group of a DP IN adapter (`port->group`), 1..=7, or 0.
    pub group: u8,
    /// The adapter at the other end of this adapter's link.
    pub remote: Option<PortRef>,
    in_hops: TagSet<u64>,
    out_hops: TagSet<u64>,
}

impl Port {
    /// An adapter that has not been read.
    #[must_use]
    pub fn empty(number: u8) -> Self {
        Self {
            number,
            header: AdapterHeader::default(),
            kind: AdapterType::Inactive,
            disabled: number != 0,
            cap_phy: 0,
            cap_usb4: 0,
            cap_adap: 0,
            ctl_credits: 0,
            total_credits: 0,
            dual: None,
            link_nr: 0,
            bonded: false,
            cap_tmu: 0,
            dp_resource: false,
            group: 0,
            remote: None,
            in_hops: TagSet::with_usable(0),
            out_hops: TagSet::with_usable(0),
        }
    }

    /// From its configuration header (`tb_init_port()`'s read).
    #[must_use]
    pub fn from_header(number: u8, header: AdapterHeader) -> Self {
        let mut p = Self::empty(number);
        p.header = header;
        p.kind = header.adapter_type();
        p.disabled = false;
        p.total_credits = header.total_credits();
        p.in_hops = TagSet::with_usable(hop_mask(header.max_in_hop_id));
        p.out_hops = TagSet::with_usable(hop_mask(header.max_out_hop_id));
        p
    }

    /// A lane adapter (`tb_port_is_null()`)?
    #[must_use]
    pub const fn is_lane(&self) -> bool {
        matches!(self.kind, AdapterType::Lane)
    }

    /// A DP IN or DP OUT adapter?
    #[must_use]
    pub const fn is_dp(&self) -> bool {
        matches!(self.kind, AdapterType::DpIn | AdapterType::DpOut)
    }

    /// Allocate an input (`input`) or output HopID in `min..=max`
    /// (`tb_port_alloc_hopid()`): below [`TB_PATH_MIN_HOPID`] only on the
    /// NHI adapter; `max` is capped at the adapter's maximum. The lowest
    /// free one, or `None`.
    pub fn alloc_hopid(&mut self, input: bool, min: u16, max: Option<u16>) -> Option<u16> {
        let port_max = if input {
            self.header.max_in_hop_id
        } else {
            self.header.max_out_hop_id
        };
        let min = if matches!(self.kind, AdapterType::Nhi) {
            min
        } else {
            min.max(TB_PATH_MIN_HOPID)
        };
        let max = match max {
            Some(m) if m <= port_max => m,
            _ => port_max,
        };
        let range = range_mask(min, max);
        let set = if input {
            &mut self.in_hops
        } else {
            &mut self.out_hops
        };
        set.reserve_in(range).map(u16::from)
    }

    /// Give a HopID back (`tb_port_release_in_hopid()` / `_out_`).
    pub fn release_hopid(&mut self, input: bool, hopid: u16) {
        if hopid > MAX_TRACKED_HOPID {
            return;
        }
        let set = if input {
            &mut self.in_hops
        } else {
            &mut self.out_hops
        };
        set.release(hopid as u8);
    }

    /// Is HopID `hopid` allocated in the given direction?
    #[must_use]
    pub fn hopid_used(&self, input: bool, hopid: u16) -> bool {
        hopid <= MAX_TRACKED_HOPID
            && if input {
                self.in_hops.is_reserved(hopid as u8)
            } else {
                self.out_hops.is_reserved(hopid as u8)
            }
    }
}

/// HopIDs `0..=max` (capped at [`MAX_TRACKED_HOPID`]).
const fn hop_mask(max: u16) -> u64 {
    if max >= MAX_TRACKED_HOPID {
        !0
    } else {
        (1u64 << (max + 1)) - 1
    }
}

/// HopIDs `min..=max` (empty if `min > max`).
const fn range_mask(min: u16, max: u16) -> u64 {
    if min > max || min > MAX_TRACKED_HOPID {
        0
    } else {
        hop_mask(max) & !(hop_mask(min) >> 1)
    }
}

/// The capabilities Linux looks up at router allocation
/// (`tb_switch_find_vse_cap()` and `tb_switch_find_cap()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RouterCaps {
    /// `TB_VSE_CAP_PLUG_EVENTS` (`cap_plug_events`).
    pub plug_events: u16,
    /// `TB_VSE_CAP_TIME2` (`cap_vsec_tmu`).
    pub vsec_tmu: u16,
    /// `TB_VSE_CAP_LINK_CONTROLLER` (`cap_lc`).
    pub lc: u16,
    /// `TB_VSE_CAP_CP_LP` (`cap_lp`).
    pub lp: u16,
    /// `TB_SWITCH_CAP_TMU`.
    pub tmu: u16,
}

/// A router (`struct tb_switch`) with up to `P` adapters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Router<const P: usize> {
    /// Its route.
    pub route: Route,
    /// Its header as configured.
    pub header: RouterHeader,
    /// The router above, or `None` for the host router.
    pub parent: Option<RouterId>,
    /// Capabilities.
    pub caps: RouterCaps,
    /// Credit allocation parameters.
    pub credits: Credits,
    /// The link above is USB4 (not Thunderbolt 3 compatible).
    pub link_usb4: bool,
    /// Link speed in Gb/s per lane of the upstream link.
    pub link_speed: u8,
    /// Lanes of the upstream link (1 or 2).
    pub link_width: u8,
    /// PCIe tunnelling approved (`sw->authorized`); the host router always.
    pub authorized: bool,
    /// Gone (`is_unplugged`): its configuration space is unreachable.
    pub unplugged: bool,
    /// The router generation (`sw->generation`: 1-3 Thunderbolt, 4 USB4).
    pub generation: u8,
    /// Time management unit state (`sw->tmu`).
    pub tmu: crate::tmu::Tmu,
    ports: [Port; P],
}

impl<const P: usize> Router<P> {
    /// A router at `route` with `header`, every adapter unread. `None` if
    /// it has more adapters than `P`.
    #[must_use]
    pub fn new(route: Route, header: RouterHeader, parent: Option<RouterId>) -> Option<Self> {
        if header.max_port_number as usize >= P {
            return None;
        }
        let mut ports = [Port::empty(0); P];
        for (i, p) in ports.iter_mut().enumerate() {
            *p = Port::empty(i as u8);
        }
        Some(Self {
            route,
            header,
            parent,
            caps: RouterCaps::default(),
            credits: Credits::default(),
            link_usb4: false,
            link_speed: 0,
            link_width: 0,
            authorized: route.is_root(),
            unplugged: false,
            generation: crate::wire::lc::generation(
                header.vendor_id,
                header.device_id,
                header.is_usb4(),
            ),
            tmu: crate::tmu::Tmu::OFF,
            ports,
        })
    }

    /// Adapters `0..=max_port_number`.
    #[must_use]
    pub fn ports(&self) -> &[Port] {
        &self.ports[..=self.header.max_port_number as usize]
    }

    /// Adapters, mutably.
    pub fn ports_mut(&mut self) -> &mut [Port] {
        let n = self.header.max_port_number as usize;
        &mut self.ports[..=n]
    }

    /// Adapter `n`.
    #[must_use]
    pub fn port(&self, n: u8) -> Option<&Port> {
        self.ports().get(n as usize)
    }

    /// Adapter `n`, mutably.
    pub fn port_mut(&mut self, n: u8) -> Option<&mut Port> {
        self.ports_mut().get_mut(n as usize)
    }

    /// The upstream adapter (`tb_upstream_port()`).
    #[must_use]
    pub const fn upstream(&self) -> u8 {
        self.header.upstream_port_number
    }

    /// Depth in the tree.
    #[must_use]
    pub const fn depth(&self) -> u8 {
        self.route.depth()
    }

    /// Is it a USB4 router?
    #[must_use]
    pub const fn is_usb4(&self) -> bool {
        self.header.is_usb4()
    }

    /// Is adapter `n` the upstream adapter or its dual (`tb_is_upstream_port()`)?
    #[must_use]
    pub fn is_upstream(&self, n: u8) -> bool {
        if self.route.is_root() {
            return false;
        }
        let up = self.upstream();
        n == up || self.port(n).and_then(|p| p.dual) == Some(up)
    }

    /// The first adapter of type `kind` (`tb_switch_find_port()`).
    #[must_use]
    pub fn find_port(&self, kind: AdapterType) -> Option<u8> {
        self.ports()
            .iter()
            .find(|p| !p.disabled && p.kind == kind)
            .map(|p| p.number)
    }

    /// The `index`-th adapter of type `kind`, counting from adapter 0.
    #[must_use]
    pub fn nth_port(&self, kind: AdapterType, index: usize) -> Option<u8> {
        self.ports()
            .iter()
            .filter(|p| !p.disabled && p.kind == kind)
            .nth(index)
            .map(|p| p.number)
    }

    /// The USB4 port index of lane adapter `port` (`usb4_port_index()`):
    /// how many primary, non-upstream lane adapters come before it.
    #[must_use]
    pub fn usb4_port_index(&self, port: u8) -> usize {
        let mut idx = 0;
        for p in self.ports() {
            if !p.is_lane() || self.is_upstream(p.number) {
                continue;
            }
            if p.link_nr == 0 {
                if p.number == port {
                    break;
                }
                idx += 1;
            }
        }
        idx
    }

    /// Pair adjacent lane adapters (`tb_switch_default_link_ports()`).
    pub fn link_dual_ports(&mut self) {
        let mut lanes = [false; P];
        for (i, p) in self.ports().iter().enumerate() {
            lanes[i] = p.is_lane() && !p.disabled;
        }
        let pairs = crate::wire::config::dual_links(&lanes, self.header.max_port_number as usize);
        for (i, p) in self.ports_mut().iter_mut().enumerate() {
            if p.dual.is_none()
                && let Some(d) = pairs[i]
            {
                p.dual = Some(d);
                p.link_nr = u8::from((d as usize) < i);
            }
        }
    }
}

/// The routers of a domain: a table of `R` slots.
#[derive(Debug, Clone)]
pub struct Topology<const R: usize, const P: usize> {
    routers: [Option<Router<P>>; R],
}

impl<const R: usize, const P: usize> Default for Topology<R, P> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const R: usize, const P: usize> Topology<R, P> {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            routers: [const { None }; R],
        }
    }

    /// Router `id`.
    #[must_use]
    pub fn get(&self, id: RouterId) -> Option<&Router<P>> {
        self.routers.get(id as usize).and_then(Option::as_ref)
    }

    /// Router `id`, mutably.
    pub fn get_mut(&mut self, id: RouterId) -> Option<&mut Router<P>> {
        self.routers.get_mut(id as usize).and_then(Option::as_mut)
    }

    /// Adapter `r`.
    #[must_use]
    pub fn port(&self, r: PortRef) -> Option<&Port> {
        self.get(r.router)?.port(r.port)
    }

    /// Adapter `r`, mutably.
    pub fn port_mut(&mut self, r: PortRef) -> Option<&mut Port> {
        self.get_mut(r.router)?.port_mut(r.port)
    }

    /// Put `router` in the lowest free slot.
    pub fn insert(&mut self, router: Router<P>) -> Option<RouterId> {
        let i = self.routers.iter().position(Option::is_none)?;
        self.routers[i] = Some(router);
        Some(i as RouterId)
    }

    /// Remove router `id`.
    pub fn remove(&mut self, id: RouterId) -> Option<Router<P>> {
        self.routers.get_mut(id as usize)?.take()
    }

    /// Every router with its id.
    pub fn iter(&self) -> impl Iterator<Item = (RouterId, &Router<P>)> {
        self.routers
            .iter()
            .enumerate()
            .filter_map(|(i, r)| r.as_ref().map(|r| (i as RouterId, r)))
    }

    /// Number of routers.
    #[must_use]
    pub fn len(&self) -> usize {
        self.routers.iter().filter(|r| r.is_some()).count()
    }

    /// No routers?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The router at `route` (`tb_switch_find_by_route()`).
    #[must_use]
    pub fn find(&self, route: Route) -> Option<RouterId> {
        self.iter()
            .find(|(_, r)| r.route == route && !r.unplugged)
            .map(|(i, _)| i)
    }

    /// The parent's adapter a router hangs from (`tb_switch_downstream_port()`).
    #[must_use]
    pub fn downstream_port(&self, id: RouterId) -> Option<PortRef> {
        let r = self.get(id)?;
        Some(PortRef::new(r.parent?, r.route.last_port()?))
    }

    /// The next adapter on the path from `start` to `end` after `prev`
    /// (`tb_next_port_on_path()`), single-lane links: walk up through
    /// upstream adapters until the current router lies on the way to
    /// `end`'s, then down through the adapter `end`'s route names.
    #[must_use]
    pub fn next_port_on_path(
        &self,
        start: PortRef,
        end: PortRef,
        prev: Option<PortRef>,
    ) -> Option<PortRef> {
        let Some(prev) = prev else {
            return Some(start);
        };
        if prev.router == end.router {
            return (prev != end).then_some(end);
        }
        let prev_sw = self.get(prev.router)?;
        let end_sw = self.get(end.router)?;
        let prev_port = prev_sw.port(prev.port)?;
        let next = if prev_sw.route.reaches(end_sw.route) {
            let n = PortRef::new(prev.router, end_sw.route.port_at(prev_sw.depth()));
            let n_dual = prev_sw.port(n.port).and_then(|p| p.dual);
            match prev_port.remote {
                Some(remote) if n == prev || n_dual == Some(prev.port) => remote,
                _ => n,
            }
        } else if prev_sw.is_upstream(prev.port) {
            prev_port.remote?
        } else {
            PortRef::new(prev.router, prev_sw.upstream())
        };
        (next != prev).then_some(next)
    }

    /// Every adapter on the path from `start` to `end`, in order, into
    /// `out`; returns how many, or `None` if the walk does not reach `end`
    /// within `out` (`tb_for_each_port_on_path()`).
    pub fn ports_on_path(
        &self,
        start: PortRef,
        end: PortRef,
        out: &mut [PortRef],
    ) -> Option<usize> {
        let mut n = 0;
        let mut prev = None;
        while let Some(p) = self.next_port_on_path(start, end, prev) {
            *out.get_mut(n)? = p;
            n += 1;
            prev = Some(p);
        }
        (n > 0 && out[0] == start && out[n - 1] == end).then_some(n)
    }

    /// The router id and its subtree, depth first (for marking a subtree
    /// unplugged), into `out`; returns how many.
    pub fn subtree(&self, id: RouterId, out: &mut [RouterId; R]) -> usize {
        let mut n = 0;
        if self.get(id).is_none() || R == 0 {
            return 0;
        }
        out[0] = id;
        n += 1;
        let mut i = 0;
        while i < n {
            let cur = out[i];
            for (cid, r) in self.iter() {
                if r.parent == Some(cur) && n < R && !out[..n].contains(&cid) {
                    out[n] = cid;
                    n += 1;
                }
            }
            i += 1;
        }
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::config::AdapterHeader;
    use proptest::prelude::*;

    fn header(max_port: u8, upstream: u8, route: Route) -> RouterHeader {
        RouterHeader {
            max_port_number: max_port,
            upstream_port_number: upstream,
            depth: route.depth(),
            route: route.raw(),
            thunderbolt_version: 0x20,
            ..RouterHeader::default()
        }
    }

    fn adapter(kind: AdapterType, n: u8) -> Port {
        Port::from_header(
            n,
            AdapterHeader {
                kind: kind.raw(),
                port_number: n,
                max_in_hop_id: 15,
                max_out_hop_id: 15,
                ..AdapterHeader::default()
            },
        )
    }

    /// Host (lanes 1,2; PCIe down 6) with a device below lane 1 (upstream
    /// lane 1; PCIe up 3), and one more below the device's lane 2... no:
    /// below its lane 3 (lanes 3,4).
    fn topo() -> (Topology<4, 8>, RouterId, RouterId, RouterId) {
        let mut t = Topology::<4, 8>::new();
        let mut host = Router::new(Route::ROOT, header(7, 0, Route::ROOT), None).unwrap();
        for n in [1, 2] {
            *host.port_mut(n).unwrap() = adapter(AdapterType::Lane, n);
        }
        *host.port_mut(6).unwrap() = adapter(AdapterType::PcieDown, 6);
        host.link_dual_ports();
        let h = t.insert(host).unwrap();
        let r1 = Route::ROOT.downstream(1).unwrap();
        let mut dev = Router::new(r1, header(7, 1, r1), Some(h)).unwrap();
        for n in [1, 2, 3, 4] {
            *dev.port_mut(n).unwrap() = adapter(AdapterType::Lane, n);
        }
        *dev.port_mut(5).unwrap() = adapter(AdapterType::PcieUp, 5);
        *dev.port_mut(6).unwrap() = adapter(AdapterType::PcieDown, 6);
        dev.link_dual_ports();
        let d = t.insert(dev).unwrap();
        let r2 = r1.downstream(3).unwrap();
        let mut dev2 = Router::new(r2, header(7, 1, r2), Some(d)).unwrap();
        for n in [1, 2] {
            *dev2.port_mut(n).unwrap() = adapter(AdapterType::Lane, n);
        }
        *dev2.port_mut(5).unwrap() = adapter(AdapterType::PcieUp, 5);
        dev2.link_dual_ports();
        let d2 = t.insert(dev2).unwrap();
        t.port_mut(PortRef::new(h, 1)).unwrap().remote = Some(PortRef::new(d, 1));
        t.port_mut(PortRef::new(d, 1)).unwrap().remote = Some(PortRef::new(h, 1));
        t.port_mut(PortRef::new(d, 3)).unwrap().remote = Some(PortRef::new(d2, 1));
        t.port_mut(PortRef::new(d2, 1)).unwrap().remote = Some(PortRef::new(d, 3));
        (t, h, d, d2)
    }

    #[test]
    fn paths_walk_like_linux() {
        let (t, h, d, d2) = topo();
        let mut out = [PortRef::new(0, 0); 16];
        // PCIe down on the host to PCIe up on the device: 4 adapters.
        let n = t
            .ports_on_path(PortRef::new(h, 6), PortRef::new(d, 5), &mut out)
            .unwrap();
        assert_eq!(
            &out[..n],
            &[
                PortRef::new(h, 6),
                PortRef::new(h, 1),
                PortRef::new(d, 1),
                PortRef::new(d, 5)
            ]
        );
        // And back up.
        let n = t
            .ports_on_path(PortRef::new(d, 5), PortRef::new(h, 6), &mut out)
            .unwrap();
        assert_eq!(
            &out[..n],
            &[
                PortRef::new(d, 5),
                PortRef::new(d, 1),
                PortRef::new(h, 1),
                PortRef::new(h, 6)
            ]
        );
        // Two levels down.
        let n = t
            .ports_on_path(PortRef::new(h, 6), PortRef::new(d2, 5), &mut out)
            .unwrap();
        assert_eq!(n, 6);
        assert_eq!(out[3], PortRef::new(d, 3));
        assert_eq!(out[4], PortRef::new(d2, 1));
        // Dual links: lane 2 is the secondary of 1.
        let host = t.get(h).unwrap();
        assert_eq!(
            (host.port(2).unwrap().dual, host.port(2).unwrap().link_nr),
            (Some(1), 1)
        );
        assert!(t.get(d).unwrap().is_upstream(2));
        assert_eq!(t.get(d).unwrap().usb4_port_index(3), 0);
        let mut sub = [0; 4];
        assert_eq!(t.subtree(d, &mut sub), 2);
        assert_eq!(t.downstream_port(d2), Some(PortRef::new(d, 3)));
    }

    #[test]
    fn hopids_follow_linux() {
        let mut p = adapter(AdapterType::Lane, 1);
        assert_eq!(p.alloc_hopid(true, 0, None), Some(8));
        assert_eq!(p.alloc_hopid(true, 8, Some(8)), None);
        assert_eq!(p.alloc_hopid(false, 8, Some(8)), Some(8));
        p.release_hopid(true, 8);
        assert_eq!(p.alloc_hopid(true, 8, Some(8)), Some(8));
        let mut nhi = adapter(AdapterType::Nhi, 5);
        assert_eq!(nhi.alloc_hopid(true, 1, None), Some(1));
    }

    proptest! {
        #[test]
        fn hopid_allocation_stays_in_range(max in 0u16..80, min in 0u16..80, cap in proptest::option::of(0u16..80), n in 1usize..20) {
            let mut p = Port::from_header(1, AdapterHeader {
                kind: AdapterType::Lane.raw(), max_in_hop_id: max, max_out_hop_id: max, ..AdapterHeader::default()
            });
            let mut seen = std::vec::Vec::new();
            for _ in 0..n {
                if let Some(h) = p.alloc_hopid(true, min, cap) {
                    prop_assert!(h >= min.max(TB_PATH_MIN_HOPID));
                    prop_assert!(h <= max && h <= MAX_TRACKED_HOPID);
                    if let Some(c) = cap && c <= max { prop_assert!(h <= c); }
                    prop_assert!(!seen.contains(&h));
                    seen.push(h);
                }
            }
        }
    }
}
