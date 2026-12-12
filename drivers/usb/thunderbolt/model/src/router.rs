//! Routers: construction, configuration space reads and writes, lanes and
//! bonding, the TMU, Thunderbolt 3 link controllers and plug events,
//! router operations, events, and the control packets that reach them.

use sim::Instant;

use thunderbolt::wire::config::{
    ADP_PCIE_CS_0, ADP_USB3_CS_1, ADP_USB3_CS_2, ADP_USB3_CS_4, AdapterHeader, AdapterType, AdpCs4,
    AdpCs5, AdpUsb3Cs2, Hop, LANE_ADP_CS_0, LANE_ADP_CS_1, LaneAdpCs1, LcSxCtrl, PORT_CS_18,
    PORT_CS_19, PlugEventsPcieCmd, PortCs19, PortState, ROUTER_CS_5, ROUTER_CS_6, ROUTER_CS_9,
    ROUTER_CS_25, ROUTER_CS_26, RouterCs5, RouterCs26, RouterHeader, TARGET_WIDTH_DUAL, TB_LC_DESC,
    TB_LC_LINK_REQ, TB_LC_LINK_REQ_XHCI_CONNECT, TB_LC_PORT_ATTR, TB_LC_PORT_ATTR_BE,
    TB_LC_PORT_MODE, TB_LC_PORT_MODE_DPR, TB_LC_SX_CTRL, TB_PLUG_EVENTS_CS_1_DPOUT_DISABLE,
    TB_PLUG_EVENTS_CS_1_LANE_DISABLE, TB_PLUG_EVENTS_PCIE_CMD, TB_PLUG_EVENTS_PCIE_WR_DATA,
    TB_TIME_VSEC_3_CS_26, TB_TIME_VSEC_3_CS_26_TD, TMU_ADP_CS_6, TMU_RTR_CS_0, TMU_RTR_CS_3,
    TMU_RTR_CS_22, TMU_RTR_CS_24, TMU_RTR_CS_25, TmuAdpCs6, TmuRtrCs0, port_cap_id,
};
use thunderbolt::wire::ctl::{
    Address, CfgError, ErrorPkg, EventPkg, Header, Packet, PkgType, Space,
};
use thunderbolt::wire::route::Route;
use thunderbolt::wire::usb4::{RouterOp, ba_entry, ba_index};

use super::{
    Adapter, DeviceSpec, DpState, Fault, LANE_BUFFERS, Link, MAX_HOP_ID, ModelConfig, Router,
    ThunderboltModel,
};

/// Dwords of router configuration space modelled.
const SWITCH_DWORDS: usize = 0x300;
/// Dwords of adapter configuration space modelled.
const PORT_DWORDS: usize = 0x50;
/// Where the first adapter capability sits (PHY on a lane adapter, the
/// protocol adapter capability otherwise).
const CAP0: u16 = 0x10;
/// Where a lane adapter's USB4 port capability sits.
const CAP_USB4: u16 = 0x20;
/// Where a lane adapter's TMU (`TB_PORT_CAP_TIME1`) capability sits.
pub const CAP_TIME1: u16 = 0x40;
/// Where the router capability list starts: the TMU capability.
pub const ROUTER_CAP0: u16 = 0x30;
/// The router TMU capability.
pub const TMU_CAP: u16 = ROUTER_CAP0;
/// USB4: the IECS (link controller id) VSE; Thunderbolt 3: the plug
/// events VSE.
const CAP1: u16 = 0x50;
/// Thunderbolt 3: the TIME2 VSE.
const CAP_TIME2: u16 = 0x70;
/// Thunderbolt 3: the link controller VSE.
pub const LC_CAP: u16 = 0x90;
/// Where the per-port link controller registers start, relative to the
/// link controller capability, and dwords per physical port.
const LC_START: u32 = 0x20;
const LC_PORT_SIZE: u32 = 0x100;

fn adapter(kind: AdapterType, n: u8, secondary: bool, usb4: bool) -> Adapter {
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
        // Hot plug starts disabled on lane adapters; DP adapters report
        // monitors from the start.
        if kind == AdapterType::Lane {
            cfg[5] |= AdpCs5::DHP.mask();
        }
    }
    match kind {
        AdapterType::Lane => {
            // PHY at CAP0, then the USB4 port capability (USB4 primary
            // lanes), then TIME1.
            let has_usb4 = usb4 && !secondary;
            let next = if has_usb4 { CAP_USB4 } else { CAP_TIME1 };
            cfg[CAP0 as usize] = u32::from(next) | u32::from(port_cap_id::PHY) << 8;
            if has_usb4 {
                cfg[CAP_USB4 as usize] = u32::from(CAP_TIME1) | u32::from(port_cap_id::USB4) << 8;
            }
            cfg[CAP_TIME1 as usize] = u32::from(port_cap_id::TIME1) << 8;
            // Time sync disabled until the CM enables it.
            cfg[(CAP_TIME1 + TMU_ADP_CS_6) as usize] = TmuAdpCs6::DTS.mask();
            // Single lane, Gen 3 targets.
            cfg[(CAP0 + LANE_ADP_CS_1) as usize] = 0xc | 1 << 4;
        }
        AdapterType::PcieDown
        | AdapterType::PcieUp
        | AdapterType::Usb3Down
        | AdapterType::Usb3Up
        | AdapterType::DpIn
        | AdapterType::DpOut => {
            cfg[CAP0 as usize] = u32::from(port_cap_id::ADAP) << 8;
            if matches!(kind, AdapterType::Usb3Down | AdapterType::Usb3Up) {
                cfg[(CAP0 + ADP_USB3_CS_4) as usize] = 1 << 12; // MSLR 20G
            }
            if matches!(kind, AdapterType::DpIn | AdapterType::DpOut) {
                super::dp::init_adapter(&mut cfg, kind);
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
        bonded: false,
        dp: DpState::default(),
    }
}

pub(super) fn host_router(cfg: &ModelConfig) -> Router {
    use AdapterType::{DpIn, Inactive, Lane, Nhi, PcieDown, Usb3Down};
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
        (DpIn, false),
        (DpIn, false),
    ];
    let spec = DeviceSpec {
        vendor: 0x8086,
        device: 0x9a1b,
        usb4_version: cfg.host_usb4_version,
        xhci: false,
        dual_lane: true,
        bondable: true,
        below: None,
    };
    let mut r = router(&spec, &layout, 5);
    // The host TMU supports uni-directional mode.
    r.sw[(TMU_CAP + TMU_RTR_CS_0) as usize] |= TmuRtrCs0::UCAP.mask();
    for a in &mut r.ports {
        if a.kind == DpIn {
            super::dp::set_bw_mode(&mut a.cfg, cfg.dp_bw_mode);
        }
    }
    r
}

pub(super) fn device_router(spec: &DeviceSpec) -> Router {
    use AdapterType::{DpOut, Inactive, Lane, PcieDown, PcieUp, Usb3Down, Usb3Up};
    if spec.is_usb4() {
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
            (DpOut, false),
        ];
        router(spec, &layout, 1)
    } else {
        let layout = [
            (Inactive, false),
            (Lane, false),
            (Lane, true),
            (Lane, false),
            (Lane, true),
            (PcieUp, false),
            (PcieDown, false),
            (DpOut, false),
            (DpOut, false),
        ];
        router(spec, &layout, 1)
    }
}

fn router(spec: &DeviceSpec, layout: &[(AdapterType, bool)], upstream: u8) -> Router {
    let usb4 = spec.is_usb4();
    let mut sw = vec![0u32; SWITCH_DWORDS];
    let h = RouterHeader {
        vendor_id: spec.vendor,
        device_id: spec.device,
        first_cap_offset: ROUTER_CAP0 as u8,
        max_port_number: (layout.len() - 1) as u8,
        revision: 1,
        thunderbolt_version: spec.usb4_version << 5,
        ..RouterHeader::default()
    };
    sw[..5].copy_from_slice(&h.encode());
    // TMU capability (basic header) first.
    sw[TMU_CAP as usize] = u32::from(CAP1) | 3 << 8;
    if usb4 {
        // The IECS VSE (long header) ends the list.
        sw[CAP1 as usize] = 5 << 8 | 6 << 16;
        sw[CAP1 as usize + 1] = 0;
    } else {
        // Plug events (short), TIME2 (short), link controller (long).
        sw[CAP1 as usize] = u32::from(CAP_TIME2) | 5 << 8 | 1 << 16 | 0x20 << 24;
        sw[CAP1 as usize + 1] = thunderbolt::wire::config::TB_PLUG_EVENTS_CS_1_DISABLES;
        sw[CAP_TIME2 as usize] = u32::from(LC_CAP) | 5 << 8 | 3 << 16 | 0x20 << 24;
        sw[LC_CAP as usize] = 5 << 8 | 6 << 16;
        sw[LC_CAP as usize + 1] = 0;
        // Two link controllers, per-port registers from LC_START.
        sw[(LC_CAP + TB_LC_DESC) as usize] = 2 | LC_START << 8 | LC_PORT_SIZE << 16;
        if spec.bondable {
            for phys in 0..2 {
                sw[lc_port(phys) + TB_LC_PORT_ATTR as usize] = TB_LC_PORT_ATTR_BE;
            }
        }
    }
    if spec.xhci {
        sw[ROUTER_CS_6 as usize] |= 1 << 18;
    }
    let ports = layout
        .iter()
        .enumerate()
        .map(|(n, (k, sec))| adapter(*k, n as u8, *sec, usb4))
        .collect();
    Router {
        spec: spec.clone(),
        sw,
        ports,
        upstream,
        parent: None,
        alive: true,
        posted: false,
        asleep: false,
    }
}

/// Router-space offset of physical port `phys`'s link controller registers.
const fn lc_port(phys: usize) -> usize {
    LC_CAP as usize + LC_START as usize + phys * LC_PORT_SIZE as usize
}

impl ThunderboltModel {
    fn usb4(&self, id: usize) -> bool {
        self.routers[id].spec.is_usb4()
    }

    /// Reset router `id` and everything below it to power-on state, with
    /// its links training until `until`.
    pub(super) fn reset_router(&mut self, id: usize, until: Instant) {
        let fresh = if id == 0 {
            host_router(&self.cfg)
        } else {
            device_router(&self.routers[id].spec)
        };
        let r = &mut self.routers[id];
        r.sw = fresh.sw;
        r.posted = false;
        r.asleep = false;
        for (n, a) in r.ports.iter_mut().enumerate() {
            let f = &fresh.ports[n];
            a.cfg.clone_from(&f.cfg);
            a.hops.clone_from(&f.hops);
            a.bonded = false;
            let monitor = a.dp.monitor;
            a.dp = DpState {
                monitor,
                ..DpState::default()
            };
            if monitor.is_some() {
                super::dp::set_hpd(&mut a.cfg, true);
            }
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

    // -----------------------------------------------------------------
    // Lanes
    // -----------------------------------------------------------------

    /// Is the link between router `id`'s adapter `p` and its far end
    /// dual-lane (both lanes train)?
    fn link_child(&self, id: usize, p: u8) -> Option<(usize, u8, usize)> {
        // (parent, primary down adapter, child)
        let r = &self.routers[id];
        if id != 0 && (p == r.upstream || p == r.upstream + 1) {
            let (pid, pport) = r.parent?;
            return Some((pid, pport, id));
        }
        let a = r.ports.get(usize::from(p))?;
        let q = if a.secondary { p - 1 } else { p };
        let child = r.ports[usize::from(q)].child?;
        Some((id, q, child))
    }

    /// The lane adapter at the other end of router `id`'s lane `p`, if the
    /// lane is up.
    pub(super) fn remote(&self, id: usize, p: u8) -> Option<(usize, u8)> {
        let (parent, q, child) = self.link_child(id, p)?;
        let primary = &self.routers[parent].ports[usize::from(q)];
        if primary.link != Link::Up || !self.routers[child].alive {
            return None;
        }
        let lane = if id == child {
            p - self.routers[child].upstream
        } else {
            p - q
        };
        if lane == 1 && !self.routers[child].spec.dual_lane {
            return None;
        }
        if id == child {
            Some((parent, q + lane))
        } else {
            Some((child, self.routers[child].upstream + lane))
        }
    }

    pub(super) fn port_state(&self, id: usize, p: u8) -> PortState {
        let a = &self.routers[id].ports[usize::from(p)];
        if a.secondary {
            return match self.link_child(id, p) {
                Some((parent, q, child)) if self.routers[child].spec.dual_lane => {
                    match self.routers[parent].ports[usize::from(q)].link {
                        Link::Unplugged => PortState::Unplugged,
                        Link::Training(_) => PortState::Connecting,
                        Link::Up => PortState::Up,
                    }
                }
                _ => PortState::Disabled,
            };
        }
        match a.link {
            Link::Unplugged => PortState::Unplugged,
            Link::Training(_) => PortState::Connecting,
            Link::Up => PortState::Up,
        }
    }

    fn link_bonded(&self, id: usize, p: u8) -> bool {
        self.link_child(id, p)
            .is_some_and(|(parent, q, _)| self.routers[parent].ports[usize::from(q)].bonded)
    }

    /// Bond (or unbond) the link of router `id`'s lane `p` from the
    /// target widths and `LB`: bonded when all four lanes target dual
    /// width, both lanes are up and the parent's downstream lane asks.
    fn update_bonding(&mut self, id: usize, p: u8) {
        let Some((parent, q, child)) = self.link_child(id, p) else {
            return;
        };
        let target = |r: usize, a: u8| {
            self.routers[r].ports.get(usize::from(a)).map_or(0, |x| {
                LaneAdpCs1(x.cfg[(CAP0 + LANE_ADP_CS_1) as usize]).get(LaneAdpCs1::TARGET_WIDTH)
            })
        };
        let up = self.routers[child].upstream;
        let all_dual = [(parent, q), (parent, q + 1), (child, up), (child, up + 1)]
            .iter()
            .all(|&(r, a)| target(r, a) == TARGET_WIDTH_DUAL);
        let lb = LaneAdpCs1(
            self.routers[parent].ports[usize::from(q)].cfg[(CAP0 + LANE_ADP_CS_1) as usize],
        )
        .is_set(LaneAdpCs1::LB);
        let lanes_up = self.remote(parent, q).is_some() && self.remote(parent, q + 1).is_some();
        let bonded = &mut self.routers[parent].ports[usize::from(q)].bonded;
        if lb && all_dual && lanes_up {
            *bonded = true;
        } else if !lb || !all_dual {
            *bonded = false;
        }
    }

    // -----------------------------------------------------------------
    // Configuration space
    // -----------------------------------------------------------------

    pub(super) fn read_port(&mut self, id: usize, port: u8, offset: u16, now: Instant) -> u32 {
        let usb4 = self.usb4(id);
        let a = &self.routers[id].ports[usize::from(port)];
        let mut v = a.cfg.get(usize::from(offset)).copied().unwrap_or(0);
        match a.kind {
            AdapterType::Lane if offset == CAP0 + LANE_ADP_CS_0 => {
                // Single lane always; dual on downstream lanes, and on an
                // upstream lane if the router's link can be.
                let up = self.routers[id].upstream;
                let upstream = id != 0 && (port == up || port == up + 1);
                let dual = !upstream || self.routers[id].spec.bondable;
                let widths = 1 | if dual { 2 } else { 0 };
                v = (v & !(0x3f << 20)) | widths << 20 | 0x4 << 16;
            }
            AdapterType::Lane if offset == CAP0 + LANE_ADP_CS_1 => {
                // Gen 3, the width the link has, the state.
                let width = if self.link_bonded(id, port) { 2 } else { 1 };
                v = (v & !(0xf << 26 | 0x3f << 20 | 0xf << 16))
                    | 0x4 << 16
                    | width << 20
                    | u32::from(self.port_state(id, port).raw()) << 26;
            }
            AdapterType::Lane if usb4 && offset == CAP_USB4 + PORT_CS_18 => {
                // TCM: a Thunderbolt 3 router on the far end; BE: the link
                // can be bonded.
                let far = self.link_child(id, port).map(|(_, _, c)| c);
                let tbt3 = far.is_some_and(|c| c != id && !self.routers[c].spec.is_usb4());
                let be = far.is_some_and(|c| self.routers[c].spec.bondable);
                v = (v & !(1 << 8 | 1 << 9)) | u32::from(be) << 8 | u32::from(tbt3) << 9;
            }
            AdapterType::PcieDown | AdapterType::PcieUp if offset == CAP0 + ADP_PCIE_CS_0 => {
                // LTSSM: Detect until enabled, then L0.
                let l0 = v & (1 << 31) != 0;
                v = (v & !(0xf << 25)) | if l0 { 6 << 25 } else { 0 };
            }
            AdapterType::DpIn | AdapterType::DpOut => {
                v = self.dp_read(id, port, offset, v, now);
            }
            _ => {}
        }
        v
    }

    pub(super) fn write_port(
        &mut self,
        id: usize,
        port: u8,
        offset: u16,
        value: u32,
        now: Instant,
    ) {
        let kind = self.routers[id].ports[usize::from(port)].kind;
        let usb4 = self.usb4(id);
        let o = usize::from(offset);
        let old = self.routers[id].ports[usize::from(port)].cfg[o];
        // Header: only ADP_CS_4's NFC buffers and lock, ADP_CS_5's LCA and DHP.
        let rw: u32 = match offset {
            0..=3 | 6 | 7 => 0,
            4 => 0x3ff | AdpCs4::LCK.mask(),
            5 => 0xffc0_0000,
            // Capability headers are read only.
            o if o == CAP0 || (kind == AdapterType::Lane && (o == CAP_USB4 || o == CAP_TIME1)) => {
                0xffff_0000
            }
            o if kind == AdapterType::Lane && o == CAP0 + LANE_ADP_CS_0 => 0,
            _ => !0,
        };
        let new = (old & !rw) | (value & rw);
        if matches!(kind, AdapterType::DpIn | AdapterType::DpOut) && o >= usize::from(CAP0) {
            self.dp_write(id, port, offset, old, value, now);
            return;
        }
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
            AdapterType::Lane if offset == CAP0 + LANE_ADP_CS_1 => {
                let cs1 = LaneAdpCs1(new);
                let upstream =
                    id != 0 && self.link_child(id, port).is_some_and(|(_, _, c)| c == id);
                if cs1.is_set(LaneAdpCs1::LB) && !LaneAdpCs1(old).is_set(LaneAdpCs1::LB) {
                    if upstream {
                        self.violation(format!(
                            "router {id} adapter {port}: lane bonding set on an upstream adapter"
                        ));
                    } else if let Some((parent, q, child)) = self.link_child(id, port) {
                        let up = self.routers[child].upstream;
                        let all = [(parent, q), (parent, q + 1), (child, up), (child, up + 1)];
                        if all.iter().any(|&(r, a)| {
                            LaneAdpCs1(
                                self.routers[r].ports[usize::from(a)].cfg
                                    [(CAP0 + LANE_ADP_CS_1) as usize],
                            )
                            .get(LaneAdpCs1::TARGET_WIDTH)
                                != TARGET_WIDTH_DUAL
                        }) {
                            self.violation(format!(
                                "router {id} adapter {port}: lane bonding set before every lane targets dual width"
                            ));
                        }
                    }
                }
                self.update_bonding(id, port);
            }
            AdapterType::Lane if usb4 && offset == CAP_USB4 + PORT_CS_19 => {
                let was = PortCs19(old).is_set(PortCs19::DPR);
                let is = PortCs19(new).is_set(PortCs19::DPR);
                if was && !is {
                    self.port_reset(id, port, now);
                }
            }
            AdapterType::Lane if offset == CAP_TIME1 + TMU_ADP_CS_6 => {
                // Time sync changes only while the link's lower router has
                // time disruption set.
                if (old ^ new) & TmuAdpCs6::DTS.mask() != 0
                    && let Some((_, _, child)) = self.link_child(id, port)
                    && !self.time_disrupted(child)
                {
                    self.violation(format!(
                        "router {id} adapter {port}: time sync changed without time disruption on router {child}"
                    ));
                }
            }
            AdapterType::Usb3Down | AdapterType::Usb3Up if offset == CAP0 + ADP_USB3_CS_2 => {
                let cmr = new & (1 << 31);
                let bw = AdpUsb3Cs2::AUBW.mask() | AdpUsb3Cs2::ADBW.mask();
                if (old ^ new) & bw != 0 && old & (1 << 31) == 0 {
                    self.violation(format!(
                        "router {id} adapter {port}: USB3 bandwidth written without the CM request"
                    ));
                }
                // HCA follows CMR.
                let a = &mut self.routers[id].ports[usize::from(port)];
                let cs1 = &mut a.cfg[usize::from(CAP0 + ADP_USB3_CS_1)];
                *cs1 = (*cs1 & !(1 << 31)) | cmr;
            }
            _ => {}
        }
    }

    /// The downstream port reset of router `id`'s lane `port` finished: the
    /// port comes back locked with its link retraining; whatever is below
    /// resets with it.
    fn port_reset(&mut self, id: usize, port: u8, now: Instant) {
        self.stats.port_resets += 1;
        let until = now + self.cfg.train;
        let a = &mut self.routers[id].ports[usize::from(port)];
        a.cfg[4] |= AdpCs4::LCK.mask();
        a.bonded = false;
        if let Some(c) = a.child {
            a.link = Link::Training(until);
            self.reset_router(c, until);
        }
        self.dp_lost();
    }

    /// Is router `id` marking its time disrupted?
    pub(super) fn time_disrupted(&self, id: usize) -> bool {
        let r = &self.routers[id];
        if r.spec.is_usb4() {
            TmuRtrCs0(r.sw[(TMU_CAP + TMU_RTR_CS_0) as usize]).is_set(TmuRtrCs0::TD)
        } else {
            r.sw[(CAP_TIME2 + TB_TIME_VSEC_3_CS_26) as usize] & TB_TIME_VSEC_3_CS_26_TD != 0
        }
    }

    /// Does router `id` run its TMU synchronised to its parent (a rate set
    /// and time sync on at both ends of its link)? The host router: a rate.
    pub(super) fn tmu_running(&self, id: usize) -> bool {
        let r = &self.routers[id];
        let rate = r.sw[(TMU_CAP + TMU_RTR_CS_3) as usize] >> 16;
        if id == 0 {
            return true;
        }
        let synced = |rid: usize, p: u8| {
            self.routers[rid].ports[usize::from(p)].cfg[(CAP_TIME1 + TMU_ADP_CS_6) as usize]
                & TmuAdpCs6::DTS.mask()
                == 0
        };
        let Some((pid, pport)) = r.parent else {
            return false;
        };
        rate != 0 && synced(id, r.upstream) && synced(pid, pport)
    }

    /// The TMU rate of the router at `route` (for tests).
    #[must_use]
    pub fn tmu_rate(&self, route: Route) -> Option<u32> {
        let id = self.resolve(route).ok()?;
        Some(self.routers[id].sw[(TMU_CAP + TMU_RTR_CS_3) as usize] >> 16)
    }

    /// Does the router at `route` run its TMU in sync with its parent?
    #[must_use]
    pub fn tmu_synced(&self, route: Route) -> bool {
        self.resolve(route)
            .is_ok_and(|id| id != 0 && self.tmu_running(id))
    }

    pub(super) fn write_switch(&mut self, id: usize, offset: u16, value: u32, now: Instant) {
        let usb4 = self.usb4(id);
        let o = usize::from(offset);
        let old = self.routers[id].sw.get(o).copied().unwrap_or(0);
        match offset {
            // Vendor/device, capability offset: read only.
            0 => {}
            1 => {
                // Upstream adapter, depth (the max adapter and revision are read only).
                let r = &mut self.routers[id].sw[1];
                *r = (*r & 0xff0f_c0ff) | (value & 0x00f0_3f00);
            }
            ROUTER_CS_5 if usb4 => {
                self.routers[id].sw[o] = value;
                let cs6 = &mut self.routers[id].sw[ROUTER_CS_6 as usize];
                if !self.faults.contains(&Fault::NeverReady) {
                    *cs6 |= 1 << 24;
                }
                if value & (1 << 31) != 0 {
                    *cs6 |= 1 << 25;
                }
                if RouterCs5(value).is_set(RouterCs5::SLP) {
                    *cs6 |= 1;
                    self.routers[id].asleep = true;
                }
            }
            ROUTER_CS_6 => {}
            ROUTER_CS_26 => {
                if value & (1 << 31) != 0 {
                    self.router_op(id, value as u16);
                }
            }
            x if x == TMU_CAP + TMU_RTR_CS_3 => {
                if (old ^ value) >> 16 != 0 {
                    if !self.time_disrupted(id) {
                        self.violation(format!(
                            "router {id}: TMU rate changed without time disruption"
                        ));
                    }
                    if id != 0 && usb4 && value >> 16 != 0 && !self.routers[id].posted {
                        self.violation(format!(
                            "router {id}: TMU enabled before the grandmaster time was posted"
                        ));
                    }
                }
                self.routers[id].sw[o] = value;
            }
            x if usb4
                && (x == TMU_CAP + TMU_RTR_CS_22
                    || x == TMU_CAP + TMU_RTR_CS_22 + 1
                    || x == TMU_CAP + TMU_RTR_CS_24) =>
            {
                if !self.time_disrupted(id) {
                    self.violation(format!("router {id}: time posted without time disruption"));
                }
                self.routers[id].sw[o] = value;
            }
            x if usb4 && x == TMU_CAP + TMU_RTR_CS_25 => {
                // The post-time handshake: low 1, high all ones, then high 0.
                let sw = &mut self.routers[id].sw;
                let lo = usize::from(TMU_CAP + TMU_RTR_CS_24);
                if value == 0 && sw[lo] == 1 && sw[lo + 1] == 0xffff_ffff {
                    sw[lo] = 0;
                    sw[lo + 1] = 0;
                    self.routers[id].posted = true;
                } else {
                    sw[o] = value;
                }
            }
            x if !usb4 && x == CAP1 + 1 => {
                // Plug events VSC_CS_1: enabling lane events reports a link
                // that is already up.
                self.routers[id].sw[o] = value;
                let lanes_on = |v: u32| v & TB_PLUG_EVENTS_CS_1_LANE_DISABLE == 0;
                if !lanes_on(old) && lanes_on(value) {
                    for p in 1..self.routers[id].ports.len() as u8 {
                        let a = &self.routers[id].ports[usize::from(p)];
                        if a.kind == AdapterType::Lane
                            && !a.secondary
                            && a.child.is_some()
                            && a.link == Link::Up
                        {
                            self.event(id, p, false);
                        }
                    }
                }
            }
            x if !usb4 && x == CAP1 + TB_PLUG_EVENTS_PCIE_CMD => {
                let cmd = PlugEventsPcieCmd(value);
                if cmd.is_set(PlugEventsPcieCmd::REQ_ACK) {
                    self.stats.pcie_bridge_writes += 1;
                    if !self.pcie_up(id) {
                        self.violation(format!(
                            "router {id}: PCIe bridge write before the PCIe tunnel"
                        ));
                    }
                }
                self.routers[id].sw[o] = value & !PlugEventsPcieCmd::REQ_ACK.mask();
            }
            x if !usb4 && x == CAP1 + TB_PLUG_EVENTS_PCIE_WR_DATA => self.routers[id].sw[o] = value,
            x if !usb4 && x >= LC_CAP => self.write_lc(id, x, old, value, now),
            _ => {
                if let Some(w) = self.routers[id].sw.get_mut(o) {
                    *w = value;
                }
            }
        }
    }

    /// A write to the link controller registers of a Thunderbolt 3 router.
    pub(super) fn write_lc(&mut self, id: usize, o: u16, old: u32, value: u32, now: Instant) {
        let o = usize::from(o);
        let Some(w) = self.routers[id].sw.get_mut(o) else {
            return;
        };
        *w = value;
        let rel = o.wrapping_sub(lc_port(0));
        if o < lc_port(0) || rel >= 2 * LC_PORT_SIZE as usize {
            return;
        }
        let phys = rel / LC_PORT_SIZE as usize;
        let reg = (rel % LC_PORT_SIZE as usize) as u16;
        // Lanes 2*phys+1 (L1) and 2*phys+2 (L2).
        let lane1 = (2 * phys + 1) as u8;
        match reg {
            TB_LC_SX_CTRL => {
                let s = LcSxCtrl(value);
                let upstream_phys = id != 0 && phys == 0;
                if s.is_set(LcSxCtrl::UPSTREAM) && !upstream_phys {
                    self.violation(format!(
                        "router {id}: link controller {phys} marked upstream"
                    ));
                }
                if s.is_set(LcSxCtrl::L2C) && !s.is_set(LcSxCtrl::L1C) {
                    self.violation(format!(
                        "router {id}: link controller {phys} configured lane 2 without lane 1"
                    ));
                }
                if s.is_set(LcSxCtrl::SLP) {
                    let all = (0..2).all(|p| {
                        LcSxCtrl(self.routers[id].sw[lc_port(p) + TB_LC_SX_CTRL as usize])
                            .is_set(LcSxCtrl::SLP)
                    });
                    self.routers[id].asleep = all;
                }
            }
            TB_LC_PORT_MODE => {
                if old & TB_LC_PORT_MODE_DPR != 0 && value & TB_LC_PORT_MODE_DPR == 0 {
                    self.port_reset(id, lane1, now);
                }
            }
            TB_LC_LINK_REQ
                if value & TB_LC_LINK_REQ_XHCI_CONNECT != 0
                    && old & TB_LC_LINK_REQ_XHCI_CONNECT == 0
                    && !self.pcie_up(id) =>
            {
                self.violation(format!(
                    "router {id}: internal xHCI connected before the PCIe tunnel"
                ));
            }
            _ => {}
        }
    }

    /// Is link controller `phys` of router `id` told its port is
    /// configured (`L1C`, and `UPSTREAM` for the upstream port)?
    pub(super) fn lc_configured(&self, id: usize, phys: usize) -> bool {
        let s = LcSxCtrl(self.routers[id].sw[lc_port(phys) + TB_LC_SX_CTRL as usize]);
        s.is_set(LcSxCtrl::L1C) && (phys != 0 || id == 0 || s.is_set(LcSxCtrl::UPSTREAM))
    }

    /// Is the internal xHCI of the router at `route` connected to both
    /// lane adapters (Titan Ridge)?
    #[must_use]
    pub fn xhci_connected(&self, route: Route) -> bool {
        self.resolve(route).is_ok_and(|id| {
            !self.usb4(id)
                && (0..2).all(|p| {
                    self.routers[id].sw[lc_port(p) + TB_LC_LINK_REQ as usize]
                        & TB_LC_LINK_REQ_XHCI_CONNECT
                        != 0
                })
        })
    }

    fn router_op(&mut self, id: usize, opcode: u16) {
        let unsupported = self.faults.contains(&Fault::RouterOpUnsupported);
        let busy = self.faults.contains(&Fault::DpResourceBusy);
        let r = &mut self.routers[id];
        let ons = RouterCs26(0)
            .with(RouterCs26::OPCODE, u32::from(opcode))
            .with(RouterCs26::ONS, 1)
            .raw();
        if unsupported {
            r.sw[ROUTER_CS_26 as usize] = ons;
            return;
        }
        let metadata = r.sw[ROUTER_CS_25 as usize];
        let status = |s: u32| {
            RouterCs26(u32::from(opcode))
                .with(RouterCs26::STATUS, s)
                .raw()
        };
        match opcode {
            x if x == RouterOp::BufferAlloc as u16 => {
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
            x if x == RouterOp::QueryDpResource as u16
                || x == RouterOp::AllocDpResource as u16
                || x == RouterOp::DeallocDpResource as u16 =>
            {
                let port = (metadata & 0x3f) as usize;
                let Some(a) = r
                    .ports
                    .get_mut(port)
                    .filter(|a| a.kind == AdapterType::DpIn)
                else {
                    r.sw[ROUTER_CS_26 as usize] = status(1);
                    return;
                };
                let s = if x == RouterOp::QueryDpResource as u16 {
                    u32::from(busy || a.dp.resource)
                } else if x == RouterOp::AllocDpResource as u16 {
                    if busy || a.dp.resource {
                        1
                    } else {
                        a.dp.resource = true;
                        0
                    }
                } else {
                    let s = u32::from(!a.dp.resource);
                    a.dp.resource = false;
                    s
                };
                r.sw[ROUTER_CS_26 as usize] = status(s);
            }
            _ => r.sw[ROUTER_CS_26 as usize] = ons,
        }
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

    /// Follow a path from the hop entry `hop` of router `id`'s adapter
    /// `port` through enabled entries and up links to the protocol
    /// adapter it ends at: `(router, adapter, HopID)`. Lane adapters on the
    /// way that `need_nfc` must have non-flow-controlled buffers.
    pub(super) fn follow(
        &self,
        mut id: usize,
        mut port: u8,
        mut hop: u16,
        need_nfc: bool,
    ) -> Option<(usize, u8, u16)> {
        for _ in 0..16 {
            let a = self.routers[id].ports.get(usize::from(port))?;
            if need_nfc
                && a.kind == AdapterType::Lane
                && AdpCs4(a.cfg[4]).get(AdpCs4::NFC_BUFFERS) == 0
            {
                return None;
            }
            let h = Hop::decode(*a.hops.get(usize::from(hop))?);
            if !h.enable {
                return None;
            }
            let out = self.routers[id].ports.get(usize::from(h.out_port))?;
            if out.kind == AdapterType::Lane {
                let (rid, rp) = self.remote(id, h.out_port)?;
                id = rid;
                port = rp;
                hop = h.next_hop;
            } else {
                return Some((id, h.out_port, h.next_hop));
            }
        }
        None
    }

    /// Is the PCIe link of router `id` up: both PCIe adapters enabled, the
    /// two paths complete, and (Thunderbolt 3) the link controllers told
    /// both ends of the link are configured?
    pub(super) fn pcie_up(&self, id: usize) -> bool {
        let r = &self.routers[id];
        let Some((pid, pport)) = r.parent else {
            return false;
        };
        let Some(up) = r.ports.iter().position(|a| a.kind == AdapterType::PcieUp) else {
            return false;
        };
        let pe = |rid: usize, p: usize| {
            self.routers[rid].ports[p].cfg[usize::from(CAP0 + ADP_PCIE_CS_0)] & (1 << 31) != 0
        };
        if !pe(id, up) {
            return false;
        }
        let back = self.follow(id, up as u8, 8, false);
        let Some((dr, dp, _)) = back else {
            return false;
        };
        if dr != pid || !pe(dr, usize::from(dp)) {
            return false;
        }
        if self.follow(dr, dp, 8, false) != Some((id, up as u8, 8)) {
            return false;
        }
        if !self.usb4(id) && !self.lc_configured(id, 0) {
            return false;
        }
        if !self.usb4(pid) && !self.lc_configured(pid, usize::from(pport.saturating_sub(1) / 2)) {
            return false;
        }
        true
    }

    /// Does the PCIe link of the router at `route` work (for tests)?
    #[must_use]
    pub fn pcie_link_up(&self, route: Route) -> bool {
        self.resolve(route).is_ok_and(|id| self.pcie_up(id))
    }

    // -----------------------------------------------------------------
    // Events
    // -----------------------------------------------------------------

    /// Router `id` reports a plug or unplug on adapter `port`, if it is
    /// enumerated and has events on for it: USB4 through `ADP_CS_5.DHP`,
    /// Thunderbolt 3 through its plug events capability (lanes, DP OUT).
    pub(super) fn event(&mut self, id: usize, port: u8, unplug: bool) {
        let a = &self.routers[id].ports[usize::from(port)];
        let enabled = if self.usb4(id) {
            a.cfg[5] & AdpCs5::DHP.mask() == 0
        } else {
            let cs1 = self.routers[id].sw[usize::from(CAP1) + 1];
            match a.kind {
                AdapterType::Lane => cs1 & TB_PLUG_EVENTS_CS_1_LANE_DISABLE == 0,
                AdapterType::DpOut => cs1 & TB_PLUG_EVENTS_CS_1_DPOUT_DISABLE == 0,
                _ => false,
            }
        };
        if !self.enumerated(id) || !enabled || !self.routers[id].alive {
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

    // -----------------------------------------------------------------
    // Control packets
    // -----------------------------------------------------------------

    pub(super) fn answer(&mut self, kind: PkgType, words: Vec<u32>) {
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

    pub(super) fn handle_packet(&mut self, p: &Packet, now: Instant) {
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
                    Space::Port => self.read_port(id, addr.port, off, now),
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
                    Space::Switch => self.write_switch(id, off, *v, now),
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
}
