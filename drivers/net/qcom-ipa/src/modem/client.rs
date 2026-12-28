//! Serialized request side of the IPA modem service.
use super::{Link, Session, State, encode};
use crate::{Error, Fault, Invalid, Result, Wait};
use hw::{Bound, Diag, Sleep, lifecycle::enter};
use ipc::{
    Packet,
    qmi::{self as channel, Step},
};
use qmi::{
    Header, Kind, Message, ServiceResult,
    ipa::{
        self as wire, Extended, Init, Ready,
        control::{Clear, Config},
        filter, stats,
    },
};

/// Request bound to the remote IPA service.
#[derive(Clone, Copy, Debug)]
pub enum Request<'a> {
    /// Send the local SRAM contract.
    Initialize(&'a Init),
    /// Send the contract with the fields IPA 5.5 firmware reads.
    Describe(&'a Extended),
    /// Force or release a datapath clear.
    Clear(Clear),
    /// Peripheral configuration.
    Configure(&'a Config),
    /// Traffic accounting or quota.
    Statistics(stats::Request<'a>),
    /// Install modem-side rules.
    Install(filter::Install<'a>),
    /// Report local rule installation.
    Installed(filter::Installed<'a>),
    /// Install uplink firewall rules.
    Firewall(filter::Firewall<'a>),
    /// Offload connections.
    Add(filter::Add<'a>),
    /// Stop connection offload.
    Remove(filter::Remove<'a>),
}
impl Request<'_> {
    fn write(self, dst: &mut [u8], txn: u16) -> ServiceResult<usize> {
        match self {
            Self::Initialize(v) => v.write(dst, txn),
            Self::Describe(v) => v.write(dst, txn),
            Self::Clear(v) => v.write(dst, txn),
            Self::Configure(v) => v.write(dst, txn),
            Self::Statistics(v) => v.write(dst, txn),
            Self::Install(v) => v.write(dst, txn),
            Self::Installed(v) => v.write(dst, txn),
            Self::Firewall(v) => v.write(dst, txn),
            Self::Add(v) => v.write(dst, txn),
            Self::Remove(v) => v.write(dst, txn),
        }
    }
}
/// Successfully acknowledged command. Rejected service statuses return
/// [`Fault::Modem`] without changing the ready state.
#[derive(Clone, Copy, Debug)]
pub enum Reply<'a> {
    /// Accepted modem parameters.
    Initialized(Ready),
    /// Filter IDs or assigned handles.
    Filters(filter::Response<'a>),
    /// Data or empty acknowledgement for statistics commands.
    Statistics(stats::Data<'a>),
    /// Command with result only.
    Ack(u16),
}
impl<'a> Reply<'a> {
    fn parse(msg: Message<'a>) -> Result<Self> {
        let status = wire::status(msg, msg.header.id).map_err(|_| Fault::Message)?;
        if !status.is_ok() {
            return Err(Fault::Modem(status.error).into());
        }
        Ok(match msg.header.id {
            wire::INIT => Self::Initialized(Ready::parse(msg).map_err(|_| Fault::Message)?),
            wire::INSTALL | wire::EXTENDED | wire::ADD => {
                Self::Filters(filter::Response::parse(msg).map_err(|_| Fault::Message)?)
            }
            wire::STATS
            | wire::APN
            | wire::QUOTA
            | wire::STOP
            | wire::ENABLE_CLIENTS
            | wire::CLIENTS => Self::Statistics(
                stats::Response::parse(msg)
                    .map_err(|_| Fault::Message)?
                    .data,
            ),
            wire::CLEAR
            | wire::RELEASE
            | wire::CONFIG
            | wire::NOTIFY
            | wire::FIREWALL
            | wire::REMOVE => Self::Ack(msg.header.id),
            _ => return Err(Fault::Message.into()),
        })
    }
}
/// Unsolicited message on the modem client port.
#[derive(Clone, Copy, Debug)]
pub enum Event<'a> {
    /// A configured network quota was reached.
    Quota(stats::Quota),
    /// Completion of an asynchronous firewall change.
    Firewall(filter::FirewallStatus),
    /// Unrecognized indication, request or late reply.
    Other(Message<'a>),
    /// A known indication with malformed fields.
    Malformed(Header),
}
impl<'a> Event<'a> {
    /// Decode one unsolicited message.
    pub fn parse(msg: Message<'a>) -> Self {
        let bad = Self::Malformed(msg.header);
        match (msg.header.kind, msg.header.id) {
            (Kind::Indication, wire::REACHED) => {
                stats::Quota::reached(msg).map_or(bad, Self::Quota)
            }
            (Kind::Indication, wire::FIREWALL) => {
                filter::FirewallStatus::parse(msg).map_or(bad, Self::Firewall)
            }
            _ => Self::Other(msg),
        }
    }
}
fn error(e: channel::Error) -> Error {
    match e {
        channel::Error::Gone => Error::Gone,
        channel::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Modem,
            timeout,
        },
        channel::Error::Invalid(channel::Invalid::Encode(e)) => encode(e),
        channel::Error::Invalid(channel::Invalid::Storage) => Invalid::Capacity.into(),
        channel::Error::Invalid(_) => Invalid::State.into(),
        channel::Error::Unsupported(_) => crate::Unsupported::Service.into(),
        channel::Error::Device(channel::Fault::Transport(_)) => Fault::Transport.into(),
        channel::Error::Device(_) => Fault::Message.into(),
    }
}
impl Session {
    fn accept<'a>(&mut self, h: &impl Diag, msg: Message<'a>) -> Result<Reply<'a>> {
        let reply = Reply::parse(msg)?;
        if let Reply::Initialized(r) = reply {
            if [r.default, r.control]
                .into_iter()
                .flatten()
                .any(|id| id >= 32)
            {
                return Err(Fault::Message.into());
            }
            self.remote = Some(r);
            self.refresh(h);
        }
        Ok(reply)
    }
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>, I: AsMut<[u8]>, O: AsMut<[u8]>> Link<T, R, I, O> {
    /// Outstanding client request identifier, including after cancellation.
    pub const fn pending(&self) -> Option<Header> {
        self.channel.pending()
    }
    /// Encode a command. Publication happens on the first successful client
    /// step. An initialization failure permits another explicit attempt.
    pub fn begin(&mut self, h: &impl Diag, request: Request<'_>) -> Result<Header> {
        self.active()?;
        if self.channel.pending().is_some() {
            return Err(Invalid::Busy.into());
        }
        let init = match request {
            Request::Initialize(init) => Some(init),
            Request::Describe(all) => Some(&all.init),
            _ => None,
        };
        let refused = match init {
            Some(_) => self.session.remote.is_some(),
            None => self.session.state != State::Ready,
        };
        if refused {
            return Err(Invalid::State.into());
        }
        let header = self
            .channel
            .begin(h, |dst, txn| request.write(dst, txn))
            .map_err(error)?;
        if let Some(init) = init {
            self.session.loaded = self.session.fresh || init.skip == Some(true);
            enter(h, &mut self.session.state, State::Starting);
        }
        Ok(header)
    }
    /// Poll at most one publication and one reception on the connected port.
    /// Complete a matched reply with [`Self::complete`].
    pub fn client<P: Packet + ?Sized>(
        &mut self,
        p: &mut P,
        h: &impl Diag,
        mut event: impl FnMut(Event<'_>),
    ) -> Result<Step> {
        self.active()?;
        let result = self.channel.step(p, h, &mut |msg| event(Event::parse(msg)));
        if self.channel.state() == channel::State::Failed {
            self.disconnect(h);
        }
        result.map_err(error)
    }
    /// Consume an already matched reply without further transport I/O.
    pub fn complete(&mut self, h: &impl Diag) -> Result<Reply<'_>> {
        self.active()?;
        let msg = self.channel.complete(h).map_err(error)?;
        self.session.accept(h, msg)
    }
    /// Finish the current request on a separately serviced client port.
    /// Timeout preserves the exact command. Use [`Self::client`] when both
    /// sides share a non-reentrant QRTR router.
    pub async fn finish<P: Packet + ?Sized, H: Sleep + Diag>(
        &mut self,
        p: &mut P,
        h: &H,
        bound: Bound,
        mut event: impl FnMut(Event<'_>),
    ) -> Result<Reply<'_>> {
        self.active()?;
        let msg = self
            .channel
            .finish(p, h, bound, &mut |msg| event(Event::parse(msg)))
            .await
            .map_err(|e| {
                if matches!(
                    e,
                    channel::Error::Gone | channel::Error::Device(channel::Fault::Transport(_))
                ) {
                    self.session
                        .lost(h, self.inbox.as_mut(), self.outbox.as_mut(), false);
                }
                error(e)
            })?;
        self.session.accept(h, msg)
    }
    /// Queue and finish a single command. After a timeout or cancellation,
    /// resume with [`Self::finish`] to avoid duplicating effects.
    pub async fn call<P: Packet + ?Sized, H: Sleep + Diag>(
        &mut self,
        p: &mut P,
        h: &H,
        bound: Bound,
        request: Request<'_>,
        event: impl FnMut(Event<'_>),
    ) -> Result<Reply<'_>> {
        self.begin(h, request)?;
        self.finish(p, h, bound, event).await
    }
}
