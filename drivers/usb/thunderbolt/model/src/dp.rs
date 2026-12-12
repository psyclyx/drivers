//! DisplayPort adapters: capabilities, the CM handshake, enables, HopIDs,
//! hot plug detect, the DPRX read, and bandwidth allocation mode with the
//! DPTX's requests.

use sim::Instant;

use thunderbolt::wire::config::{
    ADP_DP_CS_0, ADP_DP_CS_1, ADP_DP_CS_2, ADP_DP_CS_3, ADP_DP_CS_8, AdapterType, AdpDpCs0,
    AdpDpCs1, AdpDpCs2, AdpDpCs3, AdpDpCs8, DP_COMMON_CAP, DP_LOCAL_CAP, DP_REMOTE_CAP, DP_STATUS,
    DP_STATUS_CTRL, DpCap, DpStatus, DpStatusCtrl,
};
use thunderbolt::wire::ctl::CfgError;
use thunderbolt::wire::dp::{cap_lanes, cap_rate, cap_set_lanes, cap_set_rate, granularity};
use thunderbolt::wire::lc::{Family, family};
use thunderbolt::wire::route::Route;

use super::{Fault, Monitor, ThunderboltModel};

/// The adapter capability of every protocol adapter.
const CAP: u16 = 0x10;

/// HBR3 x4: what every DP adapter supports.
fn hbr3_x4() -> DpCap {
    cap_set_lanes(cap_set_rate(DpCap(0), 8100), 4)
}

pub(super) fn init_adapter(cfg: &mut [u32], kind: AdapterType) {
    let c = usize::from(CAP);
    cfg[c + usize::from(DP_LOCAL_CAP)] = hbr3_x4().raw();
    // USB4 DP adapters' HopIDs are fixed: video 9, AUX 8.
    // ADP_DP_CS_0 shares its dword with the capability header.
    cfg[c + usize::from(ADP_DP_CS_0)] |= AdpDpCs0(0).with(AdpDpCs0::VIDEO_HOPID, 9).raw();
    cfg[c + usize::from(ADP_DP_CS_1)] = AdpDpCs1(0)
        .with(AdpDpCs1::AUX_TX_HOPID, 8)
        .with(AdpDpCs1::AUX_RX_HOPID, 8)
        .raw();
    let _ = kind;
}

pub(super) fn set_bw_mode(cfg: &mut [u32], on: bool) {
    let o = usize::from(CAP + DP_LOCAL_CAP);
    cfg[o] = DpCap(cfg[o]).with(DpCap::BW_MODE, u32::from(on)).raw();
}

pub(super) fn set_hpd(cfg: &mut [u32], on: bool) {
    let o = usize::from(CAP + ADP_DP_CS_2);
    cfg[o] = AdpDpCs2(cfg[o]).with(AdpDpCs2::HPD, u32::from(on)).raw();
}

fn reg(cfg: &[u32], r: u16) -> u32 {
    cfg[usize::from(CAP + r)]
}

impl ThunderboltModel {
    /// USB4 or Titan Ridge: the CM handshake applies, HopIDs are fixed
    /// (USB4 only).
    fn dp_usb4_like(&self, id: usize) -> bool {
        let s = &self.routers[id].spec;
        s.is_usb4() || family(s.vendor, s.device) == Family::TitanRidge
    }

    fn enabled(cfg: &[u32]) -> bool {
        let c = AdpDpCs0(reg(cfg, ADP_DP_CS_0));
        c.is_set(AdpDpCs0::VE) && c.is_set(AdpDpCs0::AE)
    }

    pub(super) fn dp_read(
        &mut self,
        id: usize,
        port: u8,
        offset: u16,
        v: u32,
        now: Instant,
    ) -> u32 {
        if offset == CAP + DP_COMMON_CAP
            && self.routers[id].ports[usize::from(port)].kind == AdapterType::DpIn
        {
            self.dp_update(now);
            let a = &self.routers[id].ports[usize::from(port)];
            if !a.dp.dprx_done {
                return v & !DpCap::DPRX_DONE.mask();
            }
            return v;
        }
        v
    }

    pub(super) fn dp_write(
        &mut self,
        id: usize,
        port: u8,
        offset: u16,
        old: u32,
        value: u32,
        now: Instant,
    ) {
        let usb4 = self.routers[id].spec.is_usb4();
        let usb4_like = self.dp_usb4_like(id);
        let spec = &self.routers[id].spec;
        let gen2 = thunderbolt::wire::lc::generation(spec.vendor, spec.device, usb4) >= 2;
        let input = self.routers[id].ports[usize::from(port)].kind == AdapterType::DpIn;
        let o = usize::from(offset);
        let Some(r) = offset.checked_sub(CAP) else {
            return;
        };
        let bad = |m: &mut Self, what: &str| {
            m.violation(format!("router {id} DP adapter {port}: {what}"));
        };
        let mut new = value;
        match r {
            ADP_DP_CS_0 => {
                let hop_mask = AdpDpCs0::VIDEO_HOPID.mask();
                if usb4 && (old ^ value) & hop_mask != 0 {
                    bad(self, "USB4 video HopID written");
                    new = (value & !hop_mask) | (old & hop_mask);
                }
                let was = AdpDpCs0(old).is_set(AdpDpCs0::VE);
                let is = AdpDpCs0(new).is_set(AdpDpCs0::VE);
                let (remote_set, resource) = {
                    let d = &self.routers[id].ports[usize::from(port)].dp;
                    (d.remote_set, d.resource)
                };
                if is && !was {
                    if gen2 && !remote_set {
                        bad(self, "enabled before the capabilities were exchanged");
                    }
                    if input && usb4 && !resource {
                        bad(self, "DP IN enabled without its DP resource");
                    }
                    if input {
                        self.routers[id].ports[usize::from(port)].dp.enabled_at = Some(now);
                    }
                }
                if was && !is {
                    let d = &mut self.routers[id].ports[usize::from(port)].dp;
                    d.enabled_at = None;
                    d.dprx_done = false;
                    d.remote_set = false;
                    d.handshake = false;
                }
            }
            ADP_DP_CS_1 => {
                if usb4 && old != value {
                    bad(self, "USB4 AUX HopIDs written");
                    new = old;
                }
            }
            ADP_DP_CS_2 => {
                // HPD is the adapter's.
                let hpd = AdpDpCs2::HPD.mask();
                new = (value & !hpd) | (old & hpd);
                let ca_set =
                    !AdpDpCs2(old).is_set(AdpDpCs2::CA) && AdpDpCs2(new).is_set(AdpDpCs2::CA);
                if input && ca_set {
                    if !AdpDpCs2(new).is_set(AdpDpCs2::CMMS) {
                        bad(
                            self,
                            "allocation acknowledged without CM bandwidth mode support",
                        );
                    }
                    // The DPTX takes the allocation and clears its request.
                    let gran = granularity(AdpDpCs2(new)).unwrap_or(250);
                    let adapter = &mut self.routers[id].ports[usize::from(port)];
                    let status = DpStatus(reg(&adapter.cfg, DP_STATUS));
                    adapter.dp.allocated = Some(status.get(DpStatus::ALLOCATED_BW) * gran);
                    let c8 = usize::from(CAP + ADP_DP_CS_8);
                    adapter.cfg[c8] = AdpDpCs8(adapter.cfg[c8]).without(AdpDpCs8::DR).raw();
                }
            }
            ADP_DP_CS_3 => {
                if AdpDpCs3(value).is_set(AdpDpCs3::HPDC) {
                    new = value & !AdpDpCs3::HPDC.mask();
                }
            }
            DP_LOCAL_CAP | DP_COMMON_CAP | ADP_DP_CS_8 => new = old,
            DP_REMOTE_CAP => {
                let handshake = self.routers[id].ports[usize::from(port)].dp.handshake;
                if !input && usb4_like && !handshake {
                    bad(
                        self,
                        "DP OUT remote capabilities written before the CM handshake",
                    );
                }
                self.routers[id].ports[usize::from(port)].dp.remote_set = true;
            }
            x if x == DP_STATUS_CTRL && !input => {
                // The DP OUT completes the handshake at once.
                let s = DpStatusCtrl(value);
                if s.is_set(DpStatusCtrl::CMHS) {
                    if !usb4_like {
                        bad(self, "CM handshake on a Thunderbolt 3 DP OUT");
                    }
                    self.routers[id].ports[usize::from(port)].dp.handshake = true;
                    new = s.without(DpStatusCtrl::CMHS).raw();
                }
            }
            DP_STATUS
                if input
                    && DpStatus(old ^ value).get(DpStatus::ALLOCATED_BW) != 0
                    && !AdpDpCs2(reg(
                        &self.routers[id].ports[usize::from(port)].cfg,
                        ADP_DP_CS_2,
                    ))
                    .is_set(AdpDpCs2::CMMS) =>
            {
                bad(self, "allocation written without CM bandwidth mode support");
            }
            _ => {}
        }
        if r == ADP_DP_CS_0 {
            // The capability header is read only.
            new = (new & !0xffff) | (old & 0xffff);
        }
        self.routers[id].ports[usize::from(port)].cfg[o] = new;
        self.dp_update(now);
    }

    /// Does DP IN `(id, port)` stream to a DP OUT with a monitor: what the
    /// graphics driver's DPRX read needs. Returns the DP OUT.
    pub(super) fn dp_stream(&self, id: usize, port: u8) -> Option<(usize, u8)> {
        let a = &self.routers[id].ports[usize::from(port)];
        if !Self::enabled(&a.cfg) {
            return None;
        }
        if self.routers[id].spec.is_usb4() && !a.dp.resource {
            return None;
        }
        let cs0 = AdpDpCs0(reg(&a.cfg, ADP_DP_CS_0));
        let cs1 = AdpDpCs1(reg(&a.cfg, ADP_DP_CS_1));
        let video = cs0.get(AdpDpCs0::VIDEO_HOPID) as u16;
        let aux_tx = cs1.get(AdpDpCs1::AUX_TX_HOPID) as u16;
        let aux_rx = cs1.get(AdpDpCs1::AUX_RX_HOPID) as u16;
        let (oid, oport, ohop) = self.follow(id, port, video, true)?;
        let o = &self.routers[oid].ports[usize::from(oport)];
        if o.kind != AdapterType::DpOut || !Self::enabled(&o.cfg) || o.dp.monitor.is_none() {
            return None;
        }
        let ocs0 = AdpDpCs0(reg(&o.cfg, ADP_DP_CS_0));
        let ocs1 = AdpDpCs1(reg(&o.cfg, ADP_DP_CS_1));
        if ohop != ocs0.get(AdpDpCs0::VIDEO_HOPID) as u16 {
            return None;
        }
        // AUX out: arrives at the DP OUT on its AUX RX HopID.
        let out_rx = ocs1.get(AdpDpCs1::AUX_RX_HOPID) as u16;
        if self.follow(id, port, aux_tx, false) != Some((oid, oport, out_rx)) {
            return None;
        }
        // AUX back.
        let out_tx = ocs1.get(AdpDpCs1::AUX_TX_HOPID) as u16;
        if self.follow(oid, oport, out_tx, false) != Some((id, port, aux_rx)) {
            return None;
        }
        // Capabilities exchanged both ways (Thunderbolt 2 and later).
        if !a.dp.remote_set || !o.dp.remote_set {
            return None;
        }
        if self.dp_usb4_like(oid) && self.dp_usb4_like(id) && !o.dp.handshake {
            return None;
        }
        if oid != 0 && !self.tmu_running(oid) {
            return None;
        }
        Some((oid, oport))
    }

    /// Latch the DPRX read of every streaming DP IN once the graphics
    /// driver has had `dprx_delay`; on completion a DP IN in bandwidth
    /// allocation mode (CM support set) gets the mode enabled by the DPTX,
    /// which tells the CM with a DP bandwidth notification. A DP IN that
    /// stops streaming loses its DPRX state.
    pub(super) fn dp_update(&mut self, now: Instant) {
        if self.has(Fault::DprxNeverDone) {
            return;
        }
        let mut notes = Vec::new();
        for id in 0..self.routers.len() {
            if !self.routers[id].alive {
                continue;
            }
            for port in 0..self.routers[id].ports.len() as u8 {
                let a = &self.routers[id].ports[usize::from(port)];
                if a.kind != AdapterType::DpIn {
                    continue;
                }
                let stream = self.dp_stream(id, port);
                let a = &self.routers[id].ports[usize::from(port)];
                let ready =
                    a.dp.enabled_at
                        .is_some_and(|t| now >= t + self.cfg.dprx_delay);
                match stream {
                    Some((oid, oport)) if ready && !a.dp.dprx_done => {
                        let monitor = self.routers[oid].ports[usize::from(oport)].dp.monitor;
                        let a = &mut self.routers[id].ports[usize::from(port)];
                        let remote = DpCap(reg(&a.cfg, DP_REMOTE_CAP));
                        let (mut rate, mut lanes) = (cap_rate(remote), cap_lanes(remote));
                        if let Some(m) = monitor {
                            rate = rate.min(m.rate);
                            lanes = lanes.min(m.lanes);
                        }
                        let common = cap_set_lanes(cap_set_rate(DpCap(0), rate), lanes)
                            .with(DpCap::DPRX_DONE, 1);
                        a.cfg[usize::from(CAP + DP_COMMON_CAP)] = common.raw();
                        a.dp.dprx_done = true;
                        let cs2 = AdpDpCs2(reg(&a.cfg, ADP_DP_CS_2));
                        let bw_mode = DpCap(reg(&a.cfg, DP_LOCAL_CAP)).is_set(DpCap::BW_MODE);
                        if bw_mode && cs2.is_set(AdpDpCs2::CMMS) {
                            let c8 = usize::from(CAP + ADP_DP_CS_8);
                            a.cfg[c8] = AdpDpCs8(a.cfg[c8]).with(AdpDpCs8::DPME, 1).raw();
                            notes.push((id, port));
                        }
                    }
                    None if a.dp.dprx_done => {
                        let a = &mut self.routers[id].ports[usize::from(port)];
                        a.dp.dprx_done = false;
                        let c = usize::from(CAP + DP_COMMON_CAP);
                        a.cfg[c] &= !DpCap::DPRX_DONE.mask();
                    }
                    _ => {}
                }
            }
        }
        for (id, port) in notes {
            let route = self.route_of(id);
            self.notify(route, port, CfgError::DpBw);
        }
    }

    /// A stream may have lost its far end: recompute.
    pub(super) fn dp_lost(&mut self) {
        let now = self.last_now;
        self.dp_update(now);
    }

    /// When a DP IN waiting for its DPRX read will have had `dprx_delay`.
    pub(super) fn dp_next_wake(&self) -> Option<Instant> {
        self.routers
            .iter()
            .flat_map(|r| r.ports.iter())
            .filter(|a| a.kind == AdapterType::DpIn && !a.dp.dprx_done)
            .filter_map(|a| a.dp.enabled_at.map(|t| t + self.cfg.dprx_delay))
            .min()
    }

    fn dp_out(&mut self, route: Route, port: u8) -> Option<usize> {
        let id = self.locate(route)?;
        let a = self.routers[id].ports.get(usize::from(port))?;
        (a.kind == AdapterType::DpOut).then_some(id)
    }

    /// Connect `monitor` to DP OUT `port` of the router at `route`: HPD
    /// set, and the router reports a plug on the adapter. False if there
    /// is no such DP OUT.
    pub fn connect_monitor(&mut self, route: Route, port: u8, monitor: Monitor) -> bool {
        let Some(id) = self.dp_out(route, port) else {
            return false;
        };
        let a = &mut self.routers[id].ports[usize::from(port)];
        a.dp.monitor = Some(monitor);
        set_hpd(&mut a.cfg, true);
        self.event(id, port, false);
        true
    }

    /// Disconnect the monitor of DP OUT `port` at `route`: HPD clear, an
    /// unplug reported, the stream gone.
    pub fn disconnect_monitor(&mut self, route: Route, port: u8) -> bool {
        let Some(id) = self.dp_out(route, port) else {
            return false;
        };
        let a = &mut self.routers[id].ports[usize::from(port)];
        a.dp.monitor = None;
        set_hpd(&mut a.cfg, false);
        self.event(id, port, true);
        self.dp_lost();
        true
    }

    fn dp_in(&self, route: Route, port: u8) -> Option<usize> {
        let id = self.locate(route)?;
        let a = self.routers[id].ports.get(usize::from(port))?;
        (a.kind == AdapterType::DpIn).then_some(id)
    }

    /// The graphics driver behind DP IN `port` at `route` asks for `mbps`
    /// (in bandwidth allocation mode): `ADP_DP_CS_8.DR` and the request
    /// set, a DP bandwidth notification sent. False if the DP IN is not in
    /// bandwidth allocation mode.
    pub fn dptx_request(&mut self, route: Route, port: u8, mbps: u32) -> bool {
        let Some(id) = self.dp_in(route, port) else {
            return false;
        };
        let a = &mut self.routers[id].ports[usize::from(port)];
        let c8 = usize::from(CAP + ADP_DP_CS_8);
        if !AdpDpCs8(a.cfg[c8]).is_set(AdpDpCs8::DPME) {
            return false;
        }
        let g = granularity(AdpDpCs2(reg(&a.cfg, ADP_DP_CS_2))).unwrap_or(250);
        a.cfg[c8] = AdpDpCs8(a.cfg[c8])
            .with(AdpDpCs8::DR, 1)
            .with(AdpDpCs8::REQUESTED_BW, mbps.div_ceil(g).min(255))
            .raw();
        let r = self.route_of(id);
        self.notify(r, port, CfgError::DpBw);
        true
    }

    /// What the CM last allocated to DP IN `port` at `route` and
    /// acknowledged (Mb/s), in bandwidth allocation mode.
    #[must_use]
    pub fn dp_allocated(&self, route: Route, port: u8) -> Option<u32> {
        let id = self.dp_in(route, port)?;
        self.routers[id].ports[usize::from(port)].dp.allocated
    }

    /// The estimated bandwidth the CM gave DP IN `port` at `route` (Mb/s).
    #[must_use]
    pub fn dp_estimated(&self, route: Route, port: u8) -> Option<u32> {
        let id = self.dp_in(route, port)?;
        let cs2 = AdpDpCs2(reg(
            &self.routers[id].ports[usize::from(port)].cfg,
            ADP_DP_CS_2,
        ));
        Some(cs2.get(AdpDpCs2::ESTIMATED_BW) * granularity(cs2)?)
    }

    /// The DP IN streaming to the monitor on DP OUT `port` at `route`, if
    /// its DPRX read is done: `(route, adapter)` and the link (Mb/s per
    /// lane, lanes) it trained.
    #[must_use]
    pub fn display(&self, route: Route, port: u8) -> Option<(Route, u8, Monitor)> {
        let oid = self.locate(route)?;
        for (id, r) in self.routers.iter().enumerate() {
            if !r.alive {
                continue;
            }
            for (p, a) in r.ports.iter().enumerate() {
                if a.kind != AdapterType::DpIn || !a.dp.dprx_done {
                    continue;
                }
                if self.dp_stream(id, p as u8) == Some((oid, port)) {
                    let c = DpCap(reg(&a.cfg, DP_COMMON_CAP));
                    return Some((
                        self.route_of(id),
                        p as u8,
                        Monitor {
                            rate: cap_rate(c),
                            lanes: cap_lanes(c),
                        },
                    ));
                }
            }
        }
        None
    }
}
