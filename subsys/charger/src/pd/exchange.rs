//! Serialized PHY transfers, arbitration and unsolicited messages.
use super::{Arbitration, Event, Interrupt, Phy, Report, State, Tx, Worker};
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait,
    error::{bus, local, peer},
};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    wait::{self, Paced},
};
use usb_pd::{
    Completion, Frame, Header, Message, Reset, Revision, Roles, Sop, caps, control, data,
    status::Alert,
    vdm::{self, Vdm},
};

impl<B: ?Sized, P: Phy<B> + ?Sized, H: Sleep + Diag + ?Sized> Worker<'_, B, P, H> {
    /// Bind after a debounced physical attachment or completed hard reset.
    /// The PHY and physical power path must already be in their default
    /// state. Set `vconn` only after enabling cable power.
    pub async fn attach(&mut self, source: bool, host: bool, vconn: bool) -> Result<()> {
        if !matches!(self.port.state, State::Reset | State::Detached) {
            return Err(Invalid::State.into());
        }
        let cfg = self.port.cfg;
        if (source && cfg.source.is_none()) || (!source && cfg.sink.is_none()) {
            return Err(Invalid::Role.into());
        }
        self.port.clear();
        self.port.roles = Roles {
            source,
            host,
            revision: cfg.revision,
        };
        self.port.vconn = vconn;
        enter(self.h, &mut self.port.state, State::Busy);
        let result = async {
            self.configure().await?;
            if !source {
                self.threshold(super::Threshold::Implicit).await?;
            }
            Ok(())
        }
        .await;
        self.finish(result)
    }
    pub(super) async fn configure(&mut self) -> Result<()> {
        self.phy
            .configure(self.b, self.h, self.port.roles)
            .await
            .map_err(bus)
    }
    pub(super) async fn threshold(&mut self, setting: super::Threshold) -> Result<()> {
        self.phy
            .threshold(self.b, self.h, setting)
            .await
            .map_err(bus)
    }
    fn observe(&mut self, r: Report) -> Result<()> {
        if let Some(reason) = r.interrupt {
            return Err(match reason {
                Interrupt::Detach => Fault::Detached,
                Interrupt::Hard => Fault::Reset,
                Interrupt::Fast => Fault::Fast,
                Interrupt::Loss => Fault::Lost,
            }
            .into());
        }
        if let Some(f) = r.rx
            && self.port.queued.replace(f).is_some()
        {
            return Err(Fault::Lost.into());
        }
        Ok(())
    }
    pub(super) fn header(&self, target: Sop, kind: u8) -> Result<Header> {
        let roles = match target {
            Sop::Partner => self.port.roles,
            Sop::Prime | Sop::DoublePrime if self.port.vconn => Roles {
                source: false,
                host: false,
                revision: self.port.roles.revision,
            },
            _ => return Err(Invalid::Role.into()),
        };
        Ok(Header {
            kind,
            id: self.port.seq[target as usize].id(),
            roles,
        })
    }
    pub(super) async fn send(&mut self, target: Sop, message: Message) -> Result<()> {
        if self.port.queued.is_some() {
            return Err(Invalid::Pending.into());
        }
        let tx = Tx::Message(Frame { target, message });
        let r = self.phy.transmit(self.b, self.h, tx).await.map_err(bus)?;
        self.observe(r)?;
        let outcome = r.tx.ok_or(Fault::Protocol)?;
        self.port.seq[target as usize].complete(outcome);
        match outcome {
            Completion::Sent => Ok(()),
            Completion::Discarded => Err(Fault::Discard.into()),
            Completion::Failed => Err(Fault::Failed.into()),
        }
    }
    pub(super) async fn control(&mut self, kind: u8) -> Result<()> {
        let m = Message::control(self.header(Sop::Partner, kind)?).map_err(local)?;
        self.send(Sop::Partner, m).await
    }
    pub(super) async fn capabilities(&mut self, source: bool) -> Result<()> {
        let (list, kind) = if source {
            (self.port.cfg.source, data::SOURCE_CAP)
        } else {
            (self.port.cfg.sink, data::SINK_CAP)
        };
        let Some(list) = list else {
            return self.decline().await;
        };
        let m = list
            .message(self.header(Sop::Partner, kind)?)
            .map_err(local)?;
        self.send(Sop::Partner, m).await?;
        if source && self.port.roles.source {
            self.port.advertised = Some(m);
        }
        Ok(())
    }
    pub(super) async fn decline(&mut self) -> Result<()> {
        self.control(if self.port.roles.revision == Revision::R3 {
            control::NOT_SUPPORTED
        } else {
            control::REJECT
        })
        .await
    }
    async fn arbitration(&mut self, a: Arbitration) -> Result<bool> {
        self.phy.arbitrate(self.b, self.h, a).await.map_err(bus)
    }
    // linux: tcpm_ams_start and tcpm_ams_finish. Responses do not
    // initiate an atomic message sequence.
    pub(super) async fn initiate(&mut self) -> Result<()> {
        if self.port.contract.is_none() || self.port.roles.revision != Revision::R3 {
            return Ok(());
        }
        let t = self.port.cfg.timeouts;
        if self.port.roles.source {
            self.port.blocked = true;
            if !self.arbitration(Arbitration::Block).await? {
                return Err(Fault::Power.into());
            }
            wait::delay(self.h, t.sink_tx).await;
        } else {
            let mut permission = Paced::start(self.h, Wait::Arbitration, t.response);
            loop {
                if self.arbitration(Arbitration::Sink).await? {
                    permission.ready(());
                    return Ok(());
                }
                let r = self.phy.poll(self.b, self.h).await.map_err(bus)?;
                self.observe(r)?;
                if self.port.queued.is_some() {
                    return Err(Fault::Preempted.into());
                }
                permission.not_yet_unread().await?;
            }
        }
        Ok(())
    }
    pub(super) async fn end<T>(&mut self, result: Result<T>) -> Result<T> {
        if self.port.blocked
            && !matches!(
                result,
                Err(Error::Gone | Error::Device(Fault::Reset | Fault::Detached | Fault::Fast))
            )
        {
            match self.arbitration(Arbitration::Release).await {
                Ok(true) => self.port.blocked = false,
                Ok(false) => return self.finish(Err(Fault::Power.into())),
                Err(e) => return self.finish(Err(e)),
            }
        }
        self.finish(result)
    }
    // Read at most one hardware report. Hardware owns GoodCRC generation.
    pub(super) async fn read(&mut self) -> Result<Option<Frame>> {
        if self.port.queued.is_none() {
            let r = self.phy.poll(self.b, self.h).await.map_err(bus)?;
            self.observe(r)?;
            if r.tx.is_some() {
                return Err(Fault::Protocol.into());
            }
        }
        let Some(f) = self.port.queued.take() else {
            return Ok(None);
        };
        if matches!(f.target, Sop::DebugPrime | Sop::DebugDoublePrime) {
            return Ok(Some(f));
        }
        let h = f.message.header();
        if f.target == Sop::Partner {
            let ours = self.port.roles;
            if h.roles.revision == Revision::R1
                || h.roles.host == ours.host
                || (!self.port.changing && h.roles.source == ours.source)
            {
                return Err(Fault::Protocol.into());
            }
            if h.roles.revision < ours.revision {
                if self.port.contract.is_some() {
                    return Err(Fault::Protocol.into());
                }
                self.port.roles.revision = h.roles.revision;
                self.configure().await?;
            }
        }
        Ok(self.port.seq[f.target as usize]
            .accept(&f.message)
            .then_some(f))
    }
    pub(super) async fn wait(&mut self, label: Wait, bound: Bound) -> Result<Frame> {
        let mut wait = Paced::start(self.h, label, bound);
        loop {
            if let Some(f) = self.read().await? {
                return Ok(wait.ready(f));
            }
            wait.not_yet_unread().await?;
        }
    }
    pub(super) async fn reply(&mut self, label: Wait, bound: Bound) -> Result<Message> {
        let f = self.wait(label, bound).await?;
        if f.target != Sop::Partner {
            return self.defer(f);
        }
        let m = f.message;
        if m.is_control(control::REJECT) || m.is_control(control::NOT_SUPPORTED) {
            return Err(Fault::Reject.into());
        }
        if m.is_control(control::WAIT) {
            self.port.retry = self.h.now() + self.port.cfg.timeouts.retry;
            return Err(Fault::Wait.into());
        }
        if m.is_control(control::SOFT_RESET) {
            if self.port.negotiating {
                return Err(Fault::Protocol.into());
            }
            self.on_soft().await?;
            return Err(Fault::Soft.into());
        }
        Ok(m)
    }
    // A fresh packet was already accepted. Mark it for direct dispatch
    // so that sequence filtering is not applied a second time.
    pub(super) fn defer<T>(&mut self, f: Frame) -> Result<T> {
        if self.port.deferred.replace(f).is_some() {
            return Err(Fault::Lost.into());
        }
        Err(Fault::Preempted.into())
    }
    pub(super) async fn expect(&mut self, kind: u8, label: Wait, bound: Bound) -> Result<()> {
        let m = self.reply(label, bound).await?;
        if !m.is_control(kind) {
            return self.defer(Frame {
                target: Sop::Partner,
                message: m,
            });
        }
        Ok(())
    }
    async fn on_soft(&mut self) -> Result<()> {
        self.port.proposal = None;
        self.port.swap = None;
        self.control(control::ACCEPT).await?;
        if self.port.roles.source {
            self.capabilities(true).await?;
        }
        Ok(())
    }
    async fn dispatch(&mut self, f: Frame) -> Result<Event> {
        let m = f.message;
        let kind = m.header().kind;
        if f.target != Sop::Partner || m.is_extended() {
            return Ok(Event::Packet(f));
        }
        if m.count() > 0 {
            return match kind {
                data::SOURCE_CAP if !self.port.roles.source => {
                    self.remember(m)?;
                    Ok(Event::Offers(m))
                }
                data::SINK_CAP => {
                    caps::first(&m).map_err(peer)?;
                    Ok(Event::Sink(m))
                }
                data::REQUEST if self.port.roles.source => self.propose(m).await,
                data::ALERT => Ok(Event::Alert(Alert::parse(&m).map_err(peer)?)),
                _ => Ok(Event::Packet(f)),
            };
        }
        match kind {
            control::GET_SINK_CAP => self.capabilities(false).await?,
            control::GET_SOURCE_CAP => self.capabilities(true).await?,
            control::SOFT_RESET => self.on_soft().await?,
            _ => {
                if let Some(s) = super::Swap::parse(kind) {
                    self.port.swap = Some(s);
                    return Ok(Event::Swap(s));
                }
                return Ok(Event::Packet(f));
            }
        }
        Ok(Event::Responded(kind))
    }
    /// Process at most one queued or fresh packet, including automatic
    /// capability and soft-reset responses.
    pub async fn poll(&mut self) -> Result<Option<Event>> {
        self.begin(false)?;
        let result = async {
            let frame = if let Some(f) = self.port.deferred.take() {
                Some(f)
            } else {
                self.read().await?
            };
            if let Some(f) = frame {
                self.dispatch(f).await.map(Some)
            } else {
                Ok(None)
            }
        }
        .await;
        self.finish(result)
    }
    /// Refuse an unsupported request using the negotiated revision.
    pub async fn unsupported(&mut self) -> Result<()> {
        self.begin(true)?;
        let result = self.decline().await;
        self.finish(result)
    }
    /// Reset SOP sequence counters and synchronize without dropping
    /// the active power contract.
    pub async fn soft_reset(&mut self) -> Result<()> {
        self.begin(true)?;
        self.port.seq[0].reset();
        self.port.negotiating = true;
        let result = async {
            self.control(control::SOFT_RESET).await?;
            self.expect(
                control::ACCEPT,
                Wait::Response,
                self.port.cfg.timeouts.response,
            )
            .await?;
            if self.port.roles.source {
                self.capabilities(true).await?;
            }
            self.port.negotiating = false;
            Ok(())
        }
        .await;
        self.finish(result)
    }
    /// Send a hard or cable reset. A hard reset revokes the contract
    /// immediately. The caller must restore physical power before attach.
    pub async fn reset(&mut self, kind: Reset) -> Result<()> {
        if kind == Reset::Cable {
            if !self.port.vconn || self.port.modal == Some(true) {
                return Err(Invalid::Role.into());
            }
            self.begin(true)?;
        } else {
            if self.port.state == State::Detached {
                return Err(Invalid::State.into());
            }
            self.port.clear();
            enter(self.h, &mut self.port.state, State::Busy);
            self.port.negotiating = true;
        }
        let result = async {
            let tx = Tx::Signal(kind, self.port.roles.revision);
            let r = self.phy.transmit(self.b, self.h, tx).await.map_err(bus)?;
            if kind == Reset::Hard && r.interrupt == Some(Interrupt::Hard) {
                return Ok(());
            }
            self.observe(r)?;
            if r.tx != Some(Completion::Sent) {
                return Err(Fault::Failed.into());
            }
            Ok(())
        }
        .await;
        if kind == Reset::Hard && result.is_ok() {
            self.port.clear();
            enter(self.h, &mut self.port.state, State::Reset);
            return Ok(());
        }
        if kind == Reset::Cable && result.is_ok() {
            self.port.seq[1].reset();
            self.port.seq[2].reset();
        }
        self.finish(result)
    }
    /// Send a structured VDM and match its response. Attention, NAK,
    /// BUSY and responder operations have no reply. Verify the selected
    /// SOP route, command, position, SVID and negotiated version.
    pub async fn vendor(
        &mut self,
        target: Sop,
        v: Vdm,
        objects: &[u32],
    ) -> Result<Option<Message>> {
        self.begin(true)?;
        let result = async {
            let m = v
                .message(self.header(target, data::VDM)?, objects)
                .map_err(local)?;
            if v.kind == vdm::Kind::Init {
                self.initiate().await?;
            }
            self.send(target, m).await?;
            if v.kind != vdm::Kind::Init || v.command == vdm::ATTENTION {
                return Ok(None);
            }
            let t = self.port.cfg.timeouts;
            let bound = if matches!(v.command, vdm::ENTER | vdm::EXIT) {
                t.mode
            } else {
                t.vdm
            };
            let f = self.wait(Wait::Vendor, bound).await?;
            if f.target != target || f.message.count() == 0 || f.message.header().kind != data::VDM
            {
                return self.defer(f);
            }
            let reply = Vdm::parse(&f.message).map_err(peer)?;
            if reply.kind == vdm::Kind::Init {
                return self.defer(f);
            }
            if !reply.answers(v) {
                return Err(Fault::Vendor.into());
            }
            match reply.kind {
                vdm::Kind::Ack => Ok(Some(f.message)),
                vdm::Kind::Busy => Err(Fault::Wait.into()),
                _ => Err(Fault::Reject.into()),
            }
        }
        .await;
        self.end(result).await
    }
    /// Query a PD 3 single-packet extended response. Only power-related
    /// queries are supported. Unknown packets are delivered by [`Self::poll`].
    pub async fn query(&mut self, kind: u8) -> Result<Message> {
        use usb_pd::status::{PPS_STATUS, SOURCE_CAP_EXT, STATUS, Source};
        if self.port.roles.revision != Revision::R3 {
            return Err(Unsupported::Revision.into());
        }
        let ext = match kind {
            control::GET_STATUS => STATUS,
            control::GET_PPS_STATUS => PPS_STATUS,
            control::GET_SOURCE_CAP_EXT => SOURCE_CAP_EXT,
            _ => return Err(Invalid::Packet(usb_pd::Error::Header).into()),
        };
        self.begin(true)?;
        let result = async {
            self.initiate().await?;
            self.control(kind).await?;
            let m = self
                .reply(Wait::Response, self.port.cfg.timeouts.response)
                .await?;
            if !m.is_extended() || m.header().kind != ext {
                return self.defer(Frame {
                    target: Sop::Partner,
                    message: m,
                });
            }
            if ext == SOURCE_CAP_EXT {
                self.port.pdp = Some(Source::parse(&m).map_err(peer)?.watts);
            }
            Ok(m)
        }
        .await;
        self.end(result).await
    }
    /// Answer a power-related Get query using current platform telemetry.
    /// Check the data block against its wire format before transmission.
    pub async fn respond_query(&mut self, kind: u8, payload: &[u8]) -> Result<()> {
        use usb_pd::status::{self, Pps, Source, Status};
        if self.port.roles.revision != Revision::R3 {
            return Err(Unsupported::Revision.into());
        }
        let ext = match kind {
            control::GET_STATUS => status::STATUS,
            control::GET_PPS_STATUS => status::PPS_STATUS,
            control::GET_SOURCE_CAP_EXT => status::SOURCE_CAP_EXT,
            _ => return Err(Invalid::Packet(usb_pd::Error::Header).into()),
        };
        let m = Message::extended(self.header(Sop::Partner, ext)?, payload, 0).map_err(local)?;
        match ext {
            status::STATUS => {
                Status::parse(&m).map_err(local)?;
            }
            status::PPS_STATUS => {
                Pps::parse(&m).map_err(local)?;
            }
            _ => {
                Source::parse(&m).map_err(local)?;
            }
        }
        self.begin(true)?;
        let result = self.send(Sop::Partner, m).await;
        self.finish(result)
    }
    /// Report a changed operating condition or protection event.
    pub async fn alert(&mut self, alert: Alert) -> Result<()> {
        if self.port.roles.revision != Revision::R3 {
            return Err(Unsupported::Revision.into());
        }
        self.begin(true)?;
        let result = async {
            let m = Message::data(self.header(Sop::Partner, data::ALERT)?, &[alert.0])
                .map_err(local)?;
            self.initiate().await?;
            self.send(Sop::Partner, m).await
        }
        .await;
        self.end(result).await
    }
}
