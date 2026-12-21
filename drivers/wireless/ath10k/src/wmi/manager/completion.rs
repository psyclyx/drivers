//! Cross-transport completion routing.
use super::{Bss, Controller, Event, Management, Pending, Result, Rx, Station, htt, id, mgmt};
use crate::{
    Engine,
    error::PROTOCOL,
    wmi::{
        nan,
        peer::Peer,
        status,
        wake::{Payload, Report},
    },
};
use eth::MacAddr;
use hw::{Barrier, DmaBuffer, Mmio};

impl Management {
    /// Process one received message once. Use this when the caller
    /// polls [`Controller`] directly. [`Self::poll`], [`Self::issue`] and
    /// [`Self::finish`] perform this bookkeeping before delivering frames.
    pub fn observe(&mut self, msg: Rx<'_>) -> Result<()> {
        match msg {
            Rx::Wmi(bytes) => {
                let event = Event::parse(bytes)?;
                self.on_wmi(event)?;
                // Firmware can deliver a discovery termination while
                // asleep. Optional wake data cannot block resume or
                // satisfy an outstanding host command.
                if matches!(event, Event::Wake(info) if info.reason == 28)
                    && let Ok(report) = Report::parse(bytes)
                    && let Some(Payload::Event(Event::Nan(notice))) = report.payload
                {
                    self.discovery_notice(notice);
                }
            }
            Rx::Htt(bytes) if matches!(bytes.first(), Some(3 | 4)) => {
                self.on_htt(htt::Event::parse(bytes)?)?;
            }
            _ => {}
        }
        Ok(())
    }
    /// Receive one message and reconcile any matching confirmations.
    /// Pass HTT frames onward to the data plane.
    pub fn poll<'a, M: Mmio, D: DmaBuffer>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Barrier + ?Sized),
        dst: &'a mut [u8],
    ) -> Result<Option<Rx<'a>>> {
        c.check_owner(self.session)?;
        let msg = c.poll(h, dst)?;
        if let Some(event) = msg {
            let key = matches!(self.pending, Some(Pending::Key(..)));
            let r = self.observe(event);
            if key && self.pending.is_none() {
                c.reclaim(h, Engine::Command)?;
            }
            r?;
        }
        Ok(msg)
    }

    fn on_htt(&mut self, event: htt::Event<'_>) -> Result<()> {
        match event {
            htt::Event::Peer(mapped) => {
                let peer = Peer {
                    vdev: mapped.vdev,
                    mac: MacAddr(mapped.mac),
                };
                if self.port(peer.vdev).is_none() || !peer.mac.is_valid() {
                    return Err(PROTOCOL);
                }
                if let Some(old) = self.mapped(mapped.id) {
                    if old.peer != peer {
                        return Err(PROTOCOL);
                    }
                } else {
                    let station = Station {
                        peer,
                        id: mapped.id,
                        aid: self.station(peer).and_then(|s| s.aid),
                        authorized: self.station(peer).is_some_and(|s| s.authorized),
                    };
                    *self
                        .peers
                        .iter_mut()
                        .find(|entry| entry.is_none())
                        .ok_or(PROTOCOL)? = Some(station);
                }
                if self.pending == Some(Pending::Add(peer)) {
                    self.pending = None;
                }
            }
            htt::Event::Unmap(n) => {
                if let Some(entry) = self
                    .peers
                    .iter_mut()
                    .find(|entry| entry.is_some_and(|s| s.id == n))
                {
                    *entry = None;
                }
                if let Some(Pending::Remove(peer, true)) = self.pending
                    && self.station(peer).is_none()
                {
                    self.pending = None;
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn on_wmi(&mut self, event: Event<'_>) -> Result<()> {
        match event {
            Event::Nan(event) => self.discovery_notice(event),
            Event::Path(event) => return self.path_event(event),
            Event::Gtk(report) => {
                if let Some(p) = self.ports[usize::from(report.vdev)].as_mut() {
                    p.refresh = Some(report);
                }
            }
            Event::GtkFailed(i) => {
                if let Some(p) = self.ports[usize::from(i)].as_mut() {
                    p.rekey_failed = true;
                }
            }
            Event::D0Resumed if self.resume_sent && self.sleep == Some(super::Sleep::D0) => {
                self.d0_ack = true;
            }
            Event::Wake(info) => self.wake = Some(info),
            Event::Radio(on) => self.radio = on,
            Event::Pause(p) if matches!(p.reason, 1 | 4 | 5 | 7 | 8) => {
                let reason = 1 << p.reason;
                for port in self.ports.iter_mut().flatten() {
                    if p.interfaces & (1 << port.interface.id) != 0 {
                        if p.stop {
                            port.paused |= reason;
                        } else {
                            port.paused &= !reason;
                        }
                    }
                }
            }
            Event::Scan(scan)
                if scan.ended() && self.scan.is_some_and(|token| scan.matches(token)) =>
            {
                self.scan = None;
            }
            Event::Sent(v) => self.complete(core::iter::once(v))?,
            Event::Batch(batch) => self.complete(batch.records())?,
            _ => {}
        }
        let Some(pending) = self.pending else {
            return Ok(());
        };
        match (pending, event) {
            (Pending::Nan(ticket), Event::Nan(nan::Event::Response(response)))
                if ticket.matches(response, self.services) =>
            {
                self.pending = None;
                self.nan.confirm(response)?;
                self.forget_inactive();
            }
            (Pending::Roam(i, mode), Event::Notification(n))
                if i == n.vdev && n.reason == 7 && matches!(n.kind, 4 | 5 | 11) =>
            {
                self.pending = None;
                if n.kind == 5 {
                    return status(id::ROAM, n.kind);
                }
                self.port_mut(i)?.roaming = mode;
            }
            (Pending::Frequencies(i), Event::RoamChannels(c)) if i == c.vdev && c.response => {}
            (Pending::History(i), Event::RoamHistory(r)) if i == r.vdev => {}
            (Pending::Limits, Event::Limits(_)) => {}
            (Pending::Sar2, Event::Sar2(code)) => {
                self.pending = None;
                status(id::SAR2_RESULT, code)?;
            }
            (Pending::Gtk(i), Event::Gtk(report)) if i == report.vdev => {}
            (Pending::Echo(token), Event::Echo(v)) if v == token => {}
            (Pending::Start(i, channel, restart), Event::Start(v, 0, kind, code))
                if v == i && kind == u32::from(restart) =>
            {
                self.pending = None;
                status(id::VDEV_START_RESP, code)?;
                let p = self.port_mut(i)?;
                if !restart {
                    p.bss = Bss::Started;
                }
                p.channel = Some(channel);
            }
            (Pending::Stop(i), Event::Stopped(v)) if i == v => {
                let p = self.port_mut(i)?;
                p.bss = Bss::Created;
                p.channel = None;
            }
            (Pending::Delete(i), Event::Deleted(v)) if i == v => self.ports[usize::from(i)] = None,
            (Pending::Associate(p, aid, auth), Event::Association(remote, code)) if p == remote => {
                self.pending = None;
                status(id::PEER_ASSOC_CONF, code)?;
                self.associated(p, aid, auth)?;
            }
            (Pending::Remove(p, _), Event::PeerDeleted(remote)) if p == remote => {
                if self.station(p).is_some() {
                    self.pending = Some(Pending::Remove(p, true));
                    return Ok(());
                }
            }
            (Pending::Key(p, index, group), Event::Key(remote, slot, flags, code))
                if p == remote && slot == u32::from(index) && flags & 1 == u32::from(group) =>
            {
                self.pending = None;
                status(id::VDEV_INSTALL_KEY_COMPLETE, code)?;
            }
            (Pending::Scan(token, cancel), Event::Scan(scan)) if scan.matches(token) => {
                if scan.ended() {
                    if !cancel && (scan.event & (1 << 6) != 0 || scan.reason != 0) {
                        self.pending = None;
                        status(id::SCAN, scan.reason.max(1))?;
                    }
                } else if scan.started() && !cancel {
                    self.scan = Some(token);
                } else {
                    return Ok(());
                }
            }
            _ => return Ok(()),
        }
        self.pending = None;
        Ok(())
    }

    // Validate a whole bundle before releasing any mappings.
    fn complete(&mut self, records: impl Iterator<Item = mgmt::Completion>) -> Result<()> {
        let mut tags = self.tx_ids;
        for entry in records {
            if entry.id >= mgmt::DESCRIPTORS || !tags.is_reserved(entry.id as u8) {
                return Err(PROTOCOL);
            }
            tags.release(entry.id as u8);
        }
        self.tx_ids = tags;
        Ok(())
    }
}
