//! NDI and negotiated path ownership. One remote peer per local NDI.
use super::{Bss, Feature, Management, Pending, Request, Role, Station};
use crate::{
    Result,
    error::{PROTOCOL, STATE},
    wmi::{
        ids::id,
        init::INTERFACES,
        nan,
        ndp::{Action, Control, Decision, Event, Path, Target},
        peer::{Kind, Peer},
        status,
    },
};

#[derive(Default)]
pub(super) struct Paths {
    by_ndi: [Option<Path>; INTERFACES as usize],
    recent: Option<Target>,
    sequence: u64,
    transaction: u16,
}

impl Paths {
    fn next(&self) -> u16 {
        self.transaction.wrapping_add(1).max(1)
    }

    pub(super) fn submitted(&mut self, request: Control) {
        self.transaction = request.transaction;
        match request.action {
            Action::Initiate(..) => self.recent = None,
            Action::End(_) => {
                if let Some(path) = self.by_ndi[usize::from(request.vdev)].as_mut() {
                    path.ending = true;
                }
            }
        }
    }
}

impl Management {
    /// Bind a previously observed match to this NDI. Call only for a
    /// known, consenting peer. The supplied target must match the most
    /// recent in-band discovery on a live subscription. A newer match or
    /// expiry before submission invalidates this request.
    pub fn initiate(&self, vdev: u8, target: Target) -> Result<Request<'static>> {
        let control = Control {
            owner: self.session,
            transaction: self.paths.next(),
            vdev,
            action: Action::Initiate(target, self.paths.sequence),
        };
        self.check_path(control)?;
        Ok(Request::Path(control))
    }

    /// End the current path, including an unconfirmed connection.
    /// Completion requires both a response and a matching end
    /// indication. The caller must drain outstanding HTT traffic before
    /// requesting termination and unmap the remote peer afterwards.
    pub fn end_path(&self, vdev: u8) -> Result<Request<'static>> {
        let instance = self.path(vdev).ok_or(STATE)?.instance;
        let control = Control {
            owner: self.session,
            transaction: self.paths.next(),
            vdev,
            action: Action::End(instance),
        };
        self.check_path(control)?;
        Ok(Request::Path(control))
    }

    /// Firmware path identity after a successful local response.
    pub fn path(&self, vdev: u8) -> Option<Path> {
        self.paths.by_ndi.get(usize::from(vdev)).copied().flatten()
    }

    /// The HTT mapping of a mutually accepted path. Check
    /// [`Self::tx_enabled`] for radio, sleep and queue state as well.
    pub fn data_peer(&self, vdev: u8) -> Option<&Station> {
        let path = self.path(vdev)?;
        if !path.confirmed || path.ending {
            return None;
        }
        self.station(path.peer?)
    }

    pub(super) fn check_path(&self, control: Control) -> Result<()> {
        self.services.require(Feature::NanData)?;
        let vdev = control.vdev;
        let port = self.port(vdev).ok_or(STATE)?;
        if self.session != control.owner
            || control.transaction != self.paths.next()
            || port.interface.role != Role::NanData
            || !matches!(port.bss, Bss::Up(_))
        {
            return Err(STATE);
        }
        match control.action {
            Action::Initiate(target, nonce) => {
                if self.paths.recent != Some(target)
                    || self.paths.sequence != nonce
                    || !self.nan.active(target.session())
                    || !self.radio
                    || self.path(vdev).is_some()
                    || self.has_data_mapping(vdev)
                    || self
                        .paths
                        .by_ndi
                        .iter()
                        .flatten()
                        .any(|p| p.target.discovery == target.discovery)
                    || self
                        .station(Peer {
                            vdev,
                            mac: port.interface.mac,
                        })
                        .is_none()
                {
                    return Err(STATE);
                }
            }
            Action::End(instance) => {
                if self
                    .path(vdev)
                    .is_none_or(|p| p.ending || p.instance != instance)
                {
                    return Err(STATE);
                }
            }
        }
        Ok(())
    }

    fn has_data_mapping(&self, vdev: u8) -> bool {
        self.port(vdev).is_some_and(|p| {
            self.stations()
                .any(|s| s.peer.vdev == vdev && s.peer.mac != p.interface.mac)
        })
    }

    pub(super) fn path_busy(&self, vdev: u8) -> bool {
        self.port(vdev)
            .is_some_and(|p| p.interface.role == Role::NanData)
            && (self.path(vdev).is_some() || self.has_data_mapping(vdev))
    }

    pub(super) fn check_new_peer(&self, p: Peer, kind: Kind) -> Result<()> {
        let port = self.port(p.vdev).ok_or(STATE)?;
        if port.interface.role == Role::NanData {
            if p.mac == port.interface.mac {
                if kind != Kind::Default || port.bss != Bss::Created {
                    return Err(STATE);
                }
            } else if kind != Kind::NanData
                || self
                    .path(p.vdev)
                    .is_none_or(|path| path.peer != Some(p) || path.ending)
                || self.stations().any(|s| s.peer.mac == p.mac)
            {
                return Err(STATE);
            }
        } else if kind == Kind::NanData || port.interface.role == Role::Monitor {
            return Err(STATE);
        }
        Ok(())
    }

    pub(super) fn discovery_notice(&mut self, event: nan::Event<'_>) {
        self.nan.indication(event);
        match event {
            nan::Event::Match(found) if found.instance != 0 => {
                let candidate = Target {
                    subscription: found.handle,
                    instance: found.instance,
                    discovery: found.peer,
                };
                if self.nan.active(candidate.session()) {
                    self.paths.sequence = self.paths.sequence.wrapping_add(1);
                    self.paths.recent = Some(candidate);
                }
            }
            nan::Event::Expired(handle, instance)
                if self
                    .paths
                    .recent
                    .is_some_and(|t| t.subscription == handle && t.instance == instance) =>
            {
                self.paths.recent = None;
            }
            _ => self.forget_inactive(),
        }
    }

    pub(super) fn forget_inactive(&mut self) {
        if self
            .paths
            .recent
            .is_some_and(|t| !self.nan.active(t.session()))
        {
            self.paths.recent = None;
        }
    }

    pub(super) fn path_event(&mut self, event: Event<'_>) -> Result<()> {
        match event {
            Event::Indication {
                initiator: true,
                service,
                instance,
                discovery,
                peer,
                protected: false,
            } => {
                let vdev = peer.vdev;
                let own = self.port(vdev).map(|p| p.interface.mac);
                if let Some(p) = self.paths.by_ndi[usize::from(vdev)].as_mut()
                    && p.instance == instance
                    && p.target.discovery == discovery
                    && p.target.instance == service
                    && p.peer.is_none()
                    && !p.ending
                    && peer.mac.is_valid()
                    && own != Some(peer.mac)
                {
                    p.peer = Some(peer);
                }
            }
            Event::Confirm {
                peer,
                instance,
                decision,
                ..
            } => {
                let slot = &mut self.paths.by_ndi[usize::from(peer.vdev)];
                if let Some(path) = slot.as_mut()
                    && path.instance == instance
                    && !path.confirmed
                {
                    match decision {
                        Decision::Rejected if path.peer.is_none_or(|p| p == peer) => *slot = None,
                        Decision::Accepted if path.peer == Some(peer) => path.confirmed = true,
                        _ => {}
                    }
                }
            }
            Event::Ended(ends) => {
                // Validate all live-path counts before releasing any slot.
                let mut updated = self.paths.by_ndi;
                for entry in ends.records() {
                    let slot = &mut updated[usize::from(entry.peer.vdev)];
                    if slot.is_some_and(|p| {
                        p.instance == entry.instance && p.peer.is_none_or(|peer| peer == entry.peer)
                    }) {
                        if entry.remaining != 0 {
                            return Err(PROTOCOL);
                        }
                        *slot = None;
                    }
                }
                self.paths.by_ndi = updated;
                if let Some(Pending::PathEnded(vdev)) = self.pending
                    && self.path(vdev).is_none()
                {
                    self.pending = None;
                }
            }
            Event::Initiated {
                vdev,
                transaction,
                status: result,
                instance,
                ..
            } => {
                if let Some(Pending::Path(Control {
                    action: Action::Initiate(target, _),
                    vdev: expected,
                    transaction: tx,
                    ..
                })) = self.pending
                    && transaction == u32::from(tx)
                    && vdev == expected
                {
                    if result == 0
                        && (instance == 0
                            || self
                                .paths
                                .by_ndi
                                .iter()
                                .flatten()
                                .any(|p| p.instance == instance))
                    {
                        return Err(PROTOCOL);
                    }
                    self.pending = None;
                    status(id::NDP_INITIATOR_RSP, result)?;
                    self.paths.by_ndi[usize::from(vdev)] = Some(Path {
                        target,
                        instance,
                        peer: None,
                        confirmed: false,
                        ending: false,
                    });
                }
            }
            Event::Ending {
                transaction,
                status: result,
                ..
            } => {
                if let Some(Pending::Path(Control {
                    action: Action::End(_),
                    vdev,
                    transaction: tx,
                    ..
                })) = self.pending
                    && transaction == u32::from(tx)
                {
                    self.pending = None;
                    if let Some(path) = self.paths.by_ndi[usize::from(vdev)].as_mut() {
                        if result == 0 {
                            self.pending = Some(Pending::PathEnded(vdev));
                        } else {
                            path.ending = false;
                        }
                    }
                    status(id::NDP_END_RSP, result)?;
                }
            }
            Event::Indication { .. } => {}
        }
        Ok(())
    }
}
