//! The serialized MLME command owner. WMI and HTT share peer state.
//! linux: ath10k/mac.c, ath10k/wmi-tlv.c and ath10k/htt_rx.c.
use super::{
    Event, Feature, Firmware, Request, Services, Workspace,
    channel::{Channel, Policy},
    ids::id,
    init::{INTERFACES, PEERS},
    mgmt, nan, ndp,
    offload::{GTK_PORTS, Gtk, Operation, Refresh},
    peer::{Capabilities, Peer},
    regulatory::{Operation as Regulation, Sar},
    roam::{Mode, Operation as Roam},
    scan,
    setting::{Remote, Setting},
    vdev::{Interface, Role, Up},
};
use crate::{
    Controller, Engine, Invalid, Result, Rx, Service, State, Wait,
    error::{BUSY, STATE},
    htt,
};
use hw::{Barrier, DmaBuffer, Hal, Mmio, TagSet, wait};

mod completion;
mod paths;
mod power;
pub use power::{Sleep, WAKE_ENGINE, WakePolicy, WowFlags};

/// Current channel/association lifecycle of a virtual device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bss {
    /// Interface created, with no assigned channel.
    Created,
    /// Channel configured.
    Started,
    /// Activated with this BSS identity.
    Up(Up),
}

/// One virtual device and its per-interface flow control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Port {
    /// MAC address and role.
    pub interface: Interface,
    /// Current BSS state.
    pub bss: Bss,
    /// The channel after a successful start response.
    pub channel: Option<Channel>,
    /// Bitset of target TX pause reasons.
    pub paused: u32,
    /// Firmware RX steering was requested. WDI suspend temporarily stops
    /// the accelerator without clearing the per-interface selection.
    pub ipa: bool,
    /// Group key refresh was enabled on this vdev.
    pub rekeying: bool,
    /// Last firmware refresh counters. No key material is retained.
    pub refresh: Option<Refresh>,
    /// Firmware reported a failed refresh. Cleared by reinstallation.
    pub rekey_failed: bool,
    /// Current firmware background scanning mode.
    pub roaming: Mode,
}

/// Live peer mapping. Multiple firmware IDs can name the same station.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Station {
    /// Peer identity.
    pub peer: Peer,
    /// HTT peer identifier.
    pub id: u16,
    /// Association identifier after PEER_ASSOC.
    pub aid: Option<u16>,
    /// Host authorized the 802.1X controlled port.
    pub authorized: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pending {
    Nan(nan::Ticket),
    Path(ndp::Control),
    PathEnded(u8),
    Echo(u32),
    Start(u8, Channel, bool),
    Stop(u8),
    Delete(u8),
    Add(Peer),
    Remove(Peer, bool),
    Associate(Peer, u16, bool),
    Key(Peer, u8, bool),
    Gtk(u8),
    Sar2,
    Limits,
    Roam(u8, Mode),
    Frequencies(u8),
    History(u8),
    Scan(scan::Id, bool),
}
impl Pending {
    const fn label(self) -> Wait {
        Wait::Wmi(match self {
            Self::Nan(_) => id::NAN,
            Self::Path(c) => match c.action {
                ndp::Action::Initiate(..) => id::NDP_INITIATOR_RSP,
                ndp::Action::End(_) => id::NDP_END_RSP,
            },
            Self::PathEnded(_) => id::NDP_END_INDICATION,
            Self::Echo(_) => id::ECHO,
            Self::Start(..) => id::VDEV_START_RESP,
            Self::Stop(_) => id::VDEV_STOPPED,
            Self::Delete(_) => id::VDEV_DELETE_RESP,
            Self::Add(p) | Self::Remove(p, true) => return Wait::Peer(p.vdev),
            Self::Remove(_, false) => id::PEER_DELETE_RESP,
            Self::Associate(..) => id::PEER_ASSOC_CONF,
            Self::Sar2 => id::SAR2_RESULT,
            Self::Limits => id::SAR_GET_LIMITS,
            Self::Roam(..) => id::ROAM,
            Self::Frequencies(_) => id::ROAM_SCAN_CHANNEL_LIST,
            Self::History(_) => id::ROAM_SCAN_STATS,
            Self::Gtk(_) => id::GTK_OFFLOAD_STATUS,
            Self::Key(..) => id::VDEV_INSTALL_KEY_COMPLETE,
            Self::Scan(..) => id::SCAN,
        })
    }
}

/// Interface, peer and completion owner. Create one per firmware session
/// with [`Firmware::management`]. Keep all management operations and
/// incoming messages on this context. One correlated operation may be
/// outstanding at a time, alongside data and management TX completions.
pub struct Management {
    session: crate::ctrl::Session,
    services: Services,
    scan_limit: u32,
    discovery: Option<u8>,
    nan: nan::Discovery,
    paths: paths::Paths,
    chains: u8,
    spectral: Option<(u8, super::spectral::Stage)>,
    format: htt::Format,
    ports: [Option<Port>; INTERFACES as usize],
    peers: [Option<Station>; PEERS as usize],
    tx_ids: TagSet<u64>,
    scan: Option<scan::Id>,
    pending: Option<Pending>,
    radio: bool,
    sleep: Option<Sleep>,
    resume_sent: bool,
    d0_ack: bool,
    wake: Option<super::event::Wake>,
}
impl<D: DmaBuffer> Firmware<D> {
    /// Allocate an empty control owner after INIT. Use it for the entire
    /// session and discard it after isolation.
    pub fn management(&self) -> Result<Management> {
        self.ready().ok_or(STATE)?;
        let advertisement = self.advertisement().ok_or(STATE)?;
        Ok(Management {
            session: self.session.ok_or(STATE)?,
            services: advertisement.services,
            scan_limit: advertisement.scan_limit,
            discovery: None,
            nan: nan::Discovery::default(),
            paths: paths::Paths::default(),
            chains: (1 << advertisement.chains.min(3)) - 1,
            spectral: None,
            format: self.format(),
            ports: [None; INTERFACES as usize],
            peers: [None; PEERS as usize],
            tx_ids: TagSet::with_count(mgmt::DESCRIPTORS),
            scan: None,
            pending: None,
            radio: true,
            sleep: None,
            resume_sent: false,
            d0_ack: false,
            wake: None,
        })
    }
}
impl Management {
    /// Selected vdev and last spectral operation. A finite measurement
    /// still owns the selected interface until disabled.
    pub const fn spectral(&self) -> Option<(u8, super::spectral::Stage)> {
        self.spectral
    }
    /// Interface by virtual device index.
    pub fn port(&self, id: u8) -> Option<&Port> {
        self.ports.get(usize::from(id))?.as_ref()
    }
    /// Find one active peer.
    pub fn station(&self, peer: Peer) -> Option<&Station> {
        self.stations().find(|s| s.peer == peer)
    }
    /// Resolve an HTT peer identifier.
    pub fn mapped(&self, id: u16) -> Option<&Station> {
        self.stations().find(|s| s.id == id)
    }
    /// All active HTT mappings.
    pub fn stations(&self) -> impl Iterator<Item = &Station> {
        self.peers.iter().flatten()
    }
    /// Virtual device on which country discovery is active.
    pub const fn discovery(&self) -> Option<u8> {
        self.discovery
    }
    /// Firmware-managed Wi-Fi Aware state.
    pub const fn nan(&self) -> &nan::Discovery {
        &self.nan
    }
    /// Running scan.
    pub const fn scanning(&self) -> Option<scan::Id> {
        self.scan
    }
    /// Whether this interface may currently send data.
    pub fn tx_enabled(&self, vdev: u8) -> bool {
        self.sleep.is_none()
            && self.radio
            && self.port(vdev).is_some_and(|p| {
                p.interface.role != Role::Monitor
                    && (p.interface.role != Role::NanData || self.data_peer(vdev).is_some())
                    && p.paused == 0
                    && matches!(p.bss, Bss::Up(_))
            })
    }
    /// Uncompleted WMI management TX packets.
    pub fn outstanding(&self) -> u32 {
        self.tx_ids.len()
    }
    /// Expected completion, if any.
    pub fn pending(&self) -> Option<Wait> {
        self.pending.map(Pending::label)
    }
    /// Return all outstanding management IDs to the host after isolation.
    pub fn after_reset(mut self, mut cancelled: impl FnMut(u32)) {
        for tag in self.tx_ids.drain(u64::MAX) {
            cancelled(u32::from(tag));
        }
    }

    fn port_mut(&mut self, id: u8) -> Result<&mut Port> {
        self.ports
            .get_mut(usize::from(id))
            .and_then(Option::as_mut)
            .ok_or(STATE)
    }
    fn associated(&mut self, peer: Peer, aid: u16, authorized: bool) -> Result<()> {
        self.station(peer).ok_or(STATE)?;
        for s in self.peers.iter_mut().flatten().filter(|s| s.peer == peer) {
            s.aid = Some(aid);
            s.authorized = authorized;
        }
        Ok(())
    }

    fn preflight(&self, request: Request<'_>) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        let port = |i| self.port(i).ok_or(STATE);
        let ordinary = |id| {
            let p = port(id)?;
            if matches!(p.interface.role, Role::Monitor | Role::NanData) {
                Err(STATE)
            } else {
                Ok(p)
            }
        };
        let station = |p| self.station(p).ok_or(STATE);
        match request {
            Request::Path(op) => self.check_path(op)?,
            Request::Nan(transaction, op) => self.nan.check(self.services, transaction, op)?,
            Request::Roam(i, op) => {
                let p = ordinary(i)?;
                if p.interface.role != Role::Station || !matches!(p.bss, Bss::Up(_)) {
                    return Err(STATE);
                }
                match op {
                    Roam::Neighbor(_) | Roam::Request(_) => {
                        self.services.require(Feature::NeighborReport)?;
                    }
                    Roam::Monitor(_) => {}
                    _ => self.services.require(Feature::Roam)?,
                }
                match op {
                    Roam::Plan(plan)
                        if plan.mode != Mode::Off
                            && !self.services.has(Feature::DualRoam)
                            && self.ports.iter().flatten().any(|port| {
                                port.interface.id != i && port.roaming != Mode::Off
                            }) =>
                    {
                        return Err(BUSY);
                    }
                    Roam::Abort if p.roaming == Mode::Off => return Err(STATE),
                    Roam::Current => self.services.require(Feature::RoamChannels)?,
                    Roam::Channels(_, channels) => self.check_channels(channels.len())?,
                    _ => {}
                }
            }
            Request::Regulatory(Regulation::Initial(..) | Regulation::Current(..)) => {
                self.services.require(Feature::Regulatory)?;
            }
            Request::Regulatory(Regulation::Discover(i, request)) => {
                self.services.require(Feature::Dot11d)?;
                let current = if request.is_some() { None } else { Some(i) };
                if current != self.discovery || ordinary(i)?.interface.role != Role::Station {
                    return Err(STATE);
                }
            }
            Request::Regulatory(Regulation::Set(sar)) => sar.chains(self.chains)?,
            Request::Spectral(i, op) => {
                let channel = port(i)?.channel.ok_or(STATE)?;
                op.transition(i, self.spectral)?;
                if let super::spectral::Operation::Configure(cfg) = op
                    && (cfg.chains & !self.chains != 0
                        || cfg.bins == 64 && channel.definition.width() == wlan::Width::Mhz80)
                {
                    return Err(Invalid::Parameter.into());
                }
            }
            Request::Stop(i) | Request::Restart(super::vdev::Start { vdev: i, .. })
                if self.spectral.is_some_and(|(active, _)| i == active) =>
            {
                return Err(STATE);
            }
            Request::Statistics(q) => {
                port(q.vdev)?;
            }
            Request::Reception(i) => {
                self.services.require(Feature::BeaconReception)?;
                if ordinary(i)?.interface.role.ap() {
                    return Err(STATE);
                }
            }
            Request::PeerActivity(q) => {
                self.services.require(Feature::PeerStats)?;
                port(q.vdev)?;
                if let Some(mac) = q.peer {
                    station(Peer { vdev: q.vdev, mac })?;
                }
            }
            Request::Create(v) => {
                if v.role == Role::NanData {
                    self.services.require(Feature::NanData)?;
                    self.services.require(Feature::Nan)?;
                }
                if self.port(v.id).is_some()
                    || self.ports.iter().flatten().any(|p| {
                        if p.interface.role == Role::Monitor || v.role == Role::Monitor {
                            p.interface.role == v.role
                        } else {
                            p.interface.mac == v.mac
                        }
                    })
                {
                    return Err(STATE);
                }
            }
            Request::Start(v) | Request::Restart(v) => {
                let p = port(v.vdev)?;
                if matches!(request, Request::Start(_)) != (p.bss == Bss::Created)
                    || (p.interface.role == Role::Monitor) != v.passive()
                    || p.interface.role == Role::NanData
                        && (!v.ssid.is_empty()
                            || v.pmf
                            || self.path_busy(v.vdev)
                            || self
                                .station(Peer {
                                    vdev: v.vdev,
                                    mac: p.interface.mac,
                                })
                                .is_none())
                    || p.interface.role.ap() && v.channel.policy.contains(Policy::NO_AP)
                {
                    return Err(STATE);
                }
            }
            Request::Up(v) => {
                let p = port(v.vdev)?;
                if p.bss != Bss::Started {
                    return Err(STATE);
                }
                if matches!(p.interface.role, Role::Monitor | Role::NanData) {
                    if v.aid != 0 || v.bssid != p.interface.mac {
                        return Err(STATE);
                    }
                } else if !p.interface.role.ap()
                    && station(Peer {
                        vdev: v.vdev,
                        mac: v.bssid,
                    })?
                    .aid != Some(v.aid)
                {
                    return Err(STATE);
                }
            }
            Request::Down(i)
                if self.path_busy(i)
                    || port(i)?.ipa
                    || port(i)?.roaming != Mode::Off
                    || !matches!(port(i)?.bss, Bss::Up(_)) =>
            {
                return Err(STATE);
            }
            Request::Offload(i, op) => {
                let p = ordinary(i)?;
                let ap = p.interface.role.ap();
                if let Some(feature) = op.feature(ap) {
                    self.services.require(feature)?;
                }
                if ap
                    && matches!(
                        op,
                        Operation::Gtk(_)
                            | Operation::Keepalive(_)
                            | Operation::Beacon(_)
                            | Operation::ChannelSwitch(_)
                            | Operation::SaQuery(..)
                    )
                {
                    return Err(STATE);
                }
                if let Operation::Gtk(g) = op
                    && g.active()
                {
                    if !matches!(p.bss, Bss::Up(_)) {
                        return Err(STATE);
                    }
                    if !p.rekeying
                        && self.ports.iter().flatten().filter(|v| v.rekeying).count() >= GTK_PORTS
                    {
                        return Err(BUSY);
                    }
                }
            }
            Request::Ipa(interface, enable) => {
                let p = ordinary(interface.id)?;
                if interface != p.interface || !matches!(p.bss, Bss::Up(_)) || p.ipa == enable {
                    return Err(STATE);
                }
                if !interface.role.ap() {
                    self.services.require(Feature::IpaStation)?;
                }
            }
            Request::Stop(i) if port(i)?.bss != Bss::Started => return Err(STATE),
            Request::Delete(i) => {
                if port(i)?.bss != Bss::Created
                    || self.discovery == Some(i)
                    || self.scan.is_some_and(|v| v.vdev == i)
                    || self.stations().any(|s| s.peer.vdev == i)
                    || !self.tx_ids.is_empty()
                {
                    return Err(STATE);
                }
            }
            Request::Add(peer, kind) => {
                self.check_new_peer(peer, kind)?;
                if self.station(peer).is_some() {
                    return Err(STATE);
                }
                if self.peers.iter().all(Option::is_some) {
                    return Err(BUSY);
                }
            }
            Request::Associate(a) => {
                ordinary(a.peer.vdev)?;
                station(a.peer)?;
                if port(a.peer.vdev)?.bss == Bss::Created {
                    return Err(STATE);
                }
            }
            Request::Remove(peer)
                if port(peer.vdev)?.interface.role == Role::NanData
                    && (self.path(peer.vdev).is_some()
                        || peer.mac == port(peer.vdev)?.interface.mac
                            && (self.path_busy(peer.vdev)
                                || matches!(port(peer.vdev)?.bss, Bss::Up(_)))) =>
            {
                return Err(STATE);
            }
            Request::Flush(peer, _)
            | Request::Remove(peer)
            | Request::Set(Setting::Peer(peer, ..) | Setting::Client(peer, ..)) => {
                station(peer)?;
            }
            Request::Key(key) => {
                ordinary(key.peer.vdev)?;
                if !key.group {
                    station(key.peer)?;
                }
            }
            Request::Template(t) => {
                self.services.require(Feature::Beacons)?;
                if !port(t.vdev)?.interface.role.ap() {
                    return Err(STATE);
                }
            }
            Request::Scan(scan) => {
                ordinary(scan.id.vdev)?;
                // Not every firmware that scans announces Feature::Scan.
                // Linux ath10k does not look at it either.
                if self.scan.is_some() {
                    return Err(Invalid::Pending.into());
                }
                self.check_channels(scan.channels.len())?;
            }
            Request::Channels(channels) => self.check_channels(channels.len())?,
            Request::Cancel(token) if self.scan != Some(token) => return Err(STATE),
            Request::Set(
                Setting::Interface(i, ..) | Setting::Sleep(i, _) | Setting::Station(i, ..),
            )
            | Request::Wmm(i, _) => {
                port(i)?;
            }
            Request::Wake(i, triggers, _) => {
                self.services.require(Feature::Wake)?;
                if triggers.contains(super::wake::Triggers::NAN) {
                    self.services.require(Feature::Nan)?;
                }
                ordinary(i)?;
            }
            Request::RemovePattern(i, _)
            | Request::Pattern(super::wake::Pattern { vdev: i, .. }) => {
                self.services.require(Feature::Wake)?;
                ordinary(i)?;
            }
            Request::Networks(super::wake::NetworkList { vdev: i, .. })
            | Request::StopNetworks(i) => {
                self.services.require(Feature::NetworkList)?;
                ordinary(i)?;
            }
            _ => {}
        }
        Ok(())
    }

    fn check_channels(&self, n: usize) -> Result<()> {
        if self.scan_limit != 0 && n > self.scan_limit as usize {
            Err(Invalid::Parameter.into())
        } else {
            Ok(())
        }
    }

    fn submitted(&mut self, request: Request<'_>) -> Result<()> {
        let sync = self.services.has(Feature::SyncDelete);
        // The request was checked before publication with exclusive ownership.
        self.pending = match request {
            Request::Path(op) => {
                self.paths.submitted(op);
                Some(Pending::Path(op))
            }
            Request::Nan(transaction, op) => {
                Some(Pending::Nan(self.nan.submitted(transaction, op)))
            }
            Request::Roam(i, Roam::Plan(plan)) if plan.confirm => Some(Pending::Roam(i, plan.mode)),
            Request::Roam(i, Roam::Plan(plan)) => {
                self.port_mut(i)?.roaming = plan.mode;
                None
            }
            Request::Roam(i, Roam::Current) => Some(Pending::Frequencies(i)),
            Request::Roam(i, Roam::Statistics) => Some(Pending::History(i)),
            Request::Regulatory(Regulation::Discover(i, op)) => {
                self.discovery = op.map(|_| i);
                None
            }
            Request::Regulatory(Regulation::Set(Sar::Indices(_))) => Some(Pending::Sar2),
            Request::Regulatory(Regulation::Query) => Some(Pending::Limits),
            Request::Spectral(i, op) => {
                self.spectral = op.transition(i, self.spectral)?;
                None
            }
            Request::Echo(v) => Some(Pending::Echo(v)),
            Request::Create(i) => {
                self.ports[usize::from(i.id)] = Some(Port {
                    interface: i,
                    bss: Bss::Created,
                    channel: None,
                    paused: 0,
                    ipa: false,
                    rekeying: false,
                    refresh: None,
                    rekey_failed: false,
                    roaming: Mode::Off,
                });
                None
            }
            Request::Start(v) | Request::Restart(v) => Some(Pending::Start(
                v.vdev,
                v.channel,
                matches!(request, Request::Restart(_)),
            )),
            Request::Stop(i) => Some(Pending::Stop(i)),
            Request::Up(v) => {
                self.port_mut(v.vdev)?.bss = Bss::Up(v);
                None
            }
            Request::Ipa(interface, enable) => {
                self.port_mut(interface.id)?.ipa = enable;
                None
            }
            Request::Offload(i, Operation::Gtk(Gtk::Status)) => Some(Pending::Gtk(i)),
            Request::Offload(i, Operation::Gtk(g)) => {
                let p = self.port_mut(i)?;
                p.rekeying = g.active();
                if g.active() {
                    p.rekey_failed = false;
                    p.refresh = None;
                }
                None
            }
            Request::Down(i) => {
                self.port_mut(i)?.bss = Bss::Started;
                None
            }
            Request::Delete(i) if sync => Some(Pending::Delete(i)),
            Request::Delete(i) => {
                self.ports[usize::from(i)] = None;
                None
            }
            Request::Add(peer, _) => Some(Pending::Add(peer)),
            Request::Remove(peer) => Some(Pending::Remove(peer, !sync)),
            Request::Associate(a) => {
                let auth = a.flags.contains(Capabilities::AUTH);
                if self.services.has(Feature::ConfirmAssociation) {
                    Some(Pending::Associate(a.peer, a.aid, auth))
                } else {
                    self.associated(a.peer, a.aid, auth)?;
                    None
                }
            }
            Request::Key(k) => Some(Pending::Key(k.peer, k.slot, k.group)),
            Request::Set(Setting::Peer(p, Remote::Authorize, v)) => {
                for s in self.peers.iter_mut().flatten().filter(|s| s.peer == p) {
                    s.authorized = v != 0;
                }
                None
            }
            Request::Scan(s) => Some(Pending::Scan(s.id, false)),
            Request::Cancel(id) => Some(Pending::Scan(id, true)),
            _ => None,
        };
        Ok(())
    }

    /// Submit one command without waiting. On success, [`Self::pending`]
    /// indicates whether a response must be processed. A busy source
    /// engine or credit shortage leaves the state unchanged.
    pub fn submit<M: Mmio, D: DmaBuffer>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Barrier + ?Sized),
        request: Request<'_>,
        out: &mut [u8],
    ) -> Result<()> {
        c.check_owner(self.session)?;
        if c.state() != State::Running {
            return Err(STATE);
        }
        if matches!(request, Request::Ipa(_, true))
            && !c.wdi.is_some_and(crate::wdi::Lease::running)
        {
            return Err(STATE);
        }
        if let Request::PacketLog(log) = request
            && !log.filter.is_empty()
            && c.htc().eid(Service::Log).is_none()
        {
            return Err(Invalid::Route.into());
        }
        self.preflight(request)?;
        let n = request.encode(out, self.format)?;
        let r = c.send(h, Service::Wmi, &out[..n]);
        if matches!(
            request,
            Request::Key(_) | Request::Offload(_, Operation::Gtk(_))
        ) {
            out[..n].fill(0);
        }
        r?;
        self.submitted(request)
    }

    /// Issue and wait for one operation. Events consumed while waiting
    /// are passed to `deliver` after bookkeeping, including confirmations.
    /// On cancellation, check [`Self::pending`] before issuing more work.
    /// [`Self::finish`] continues an already published operation.
    pub async fn issue<M: Mmio, D: DmaBuffer>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        request: Request<'_>,
        io: &mut Workspace<'_>,
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        c.check_owner(self.session)?;
        if c.state() != State::Running {
            return Err(STATE);
        }
        io.check(0)?;
        wait::until(
            h,
            Wait::Submit(Service::Wmi as u16),
            c.cfg.timeouts.submit,
            || {
                let mut probe = || {
                    c.present()?;
                    match self.submit(c, h, request, io.tx) {
                        Err(e) if e == BUSY => {
                            if let Some(msg) = self.poll(c, h, io.rx)? {
                                deliver(msg)?;
                            }
                            Ok(None)
                        }
                        result => result.map(Some),
                    }
                };
                probe().transpose()
            },
        )
        .await??;
        self.finish(c, h, io.rx, deliver).await
    }

    /// Continue waiting for a pending operation. A timeout retains its
    /// identity, preventing a late reply from being applied to a new
    /// operation. Reset the remote before discarding it.
    pub async fn finish<M: Mmio, D: DmaBuffer>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        scratch: &mut [u8],
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        c.check_owner(self.session)?;
        let Some(pending) = self.pending else {
            return Ok(());
        };
        let bound = if matches!(pending, Pending::Echo(_) | Pending::Key(..)) {
            c.cfg.timeouts.barrier
        } else {
            c.cfg.timeouts.operation
        };
        let r = c
            .wait_for(h, scratch, pending.label(), bound, |msg| {
                self.observe(msg)?;
                deliver(msg)?;
                Ok(self.pending.is_none().then_some(()))
            })
            .await;
        if self.pending.is_none() && matches!(pending, Pending::Key(..)) {
            c.reclaim(h, Engine::Command)?;
        }
        r
    }

    /// Send an MLME frame by reference. The descriptor ID is unique
    /// until its completion is observed. A busy target can be retried.
    pub fn transmit<M: Mmio, D: DmaBuffer>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Barrier + ?Sized),
        packet: mgmt::Packet<'_>,
        out: &mut [u8],
    ) -> Result<u32> {
        c.check_owner(self.session)?;
        if c.state() != State::Running
            || !self.radio
            || self.port(packet.vdev).is_none_or(|p| {
                matches!(p.interface.role, Role::Monitor | Role::NanData) || p.paused != 0
            })
        {
            return Err(STATE);
        }
        self.services.require(Feature::ManagementWmi)?;
        let mut tags = self.tx_ids;
        let id = u32::from(tags.reserve().ok_or(BUSY)?);
        let n = packet.encode(out, id)?;
        c.check_payload(packet.mapping)?;
        c.send(h, Service::Wmi, &out[..n])?;
        self.tx_ids = tags;
        Ok(id)
    }
}
