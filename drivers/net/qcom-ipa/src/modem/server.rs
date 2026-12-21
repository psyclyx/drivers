//! Host service. Responses and their state changes remain staged until
//! the transport accepts the entire datagram. Caller-owned operations
//! can finish asynchronously between receipt and reply.
use super::{Link, Session, encode, transport};
use crate::{Error, Fault, Invalid, Result};
use hw::Diag;
use ipc::Datagram;
use qmi::{
    Header, Kind, Message, ServiceResult, Status, code,
    ipa::{
        self as wire, Registration,
        control::{self, Config, Endpoints},
        filter::{self, Install, Installed},
    },
};
use qrtr::Address;
/// Incoming modem command awaiting caller action.
#[derive(Clone, Copy, Debug)]
pub enum Order<'a> {
    /// Requested peripheral configuration.
    Configure(Config),
    /// Install local filters. Validate policy and pin the hardware table before accepting.
    Install(Install<'a>),
    /// Peer completed a requested installation.
    Installed(Installed<'a>),
}
impl<'a> Order<'a> {
    fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        Ok(match msg.header.id {
            wire::CONFIG => Self::Configure(Config::parse(msg)?),
            wire::INSTALL | wire::EXTENDED => Self::Install(Install::parse(msg)?),
            wire::NOTIFY => Self::Installed(Installed::parse(msg)?),
            _ => return Err(qmi::ServiceError::Unexpected(msg.header)),
        })
    }
}
/// Server work frozen when either half of the connection fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServerLoss {
    /// Incoming request whose local effects may need reconciliation.
    Held(Address, Header),
    /// Unpublished response or indication.
    Queued(Address, Header),
    /// Response or indication for which delivery is unknown.
    Sending(Address, Header),
}
/// Headers retained until [Link::reset]. No payload can be replayed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interruption {
    /// Host request to the remote service.
    pub client: Option<ipc::qmi::Interrupted>,
    /// Unsettled local service operation.
    pub server: Option<ServerLoss>,
}
/// Progress on the AP service socket.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServerStep {
    /// Nothing on the socket.
    Idle,
    /// Response or indication waiting for transmit capacity.
    Blocked,
    /// An unrelated peer or non-request message was ignored.
    Ignored,
    /// A local operation is required before responding.
    Order(Header),
    /// A response or indication is ready for the next send step.
    Queued(Header),
    /// A complete datagram was accepted by the transport.
    Sent(Header),
}
#[derive(Clone, Copy)]
pub(super) struct Incoming {
    peer: Address,
    header: Header,
    len: usize,
}
#[derive(Clone, Copy)]
enum Effect {
    Register(Registration),
    Loaded(bool),
    Offered,
    None,
}
#[derive(Clone, Copy)]
pub(super) struct Pending {
    peer: Address,
    header: Header,
    len: usize,
    effect: Effect,
}
impl Session {
    fn commit(&mut self, h: &impl Diag, pending: Pending) {
        match pending.effect {
            Effect::Register(r) => {
                // An identical registration may be retransmitted after response loss.
                if self.subscription != Some((pending.peer, r)) {
                    self.indicated = false;
                }
                self.subscription = Some((pending.peer, r));
            }
            Effect::Loaded(loaded) => {
                self.loaded = loaded;
                self.fresh = loaded;
                if !loaded {
                    self.indicated = false;
                }
            }
            Effect::Offered => self.indicated = true,
            Effect::None => {}
        }
        self.refresh(h);
    }
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>, I: AsMut<[u8]>, O: AsMut<[u8]>> Link<T, R, I, O> {
    /// Unsent reply or indication.
    pub fn outgoing(&self) -> Option<Header> {
        self.outgoing.map(|p| p.header)
    }
    /// Diagnostic metadata after withdrawal of either endpoint.
    pub fn interruption(&self) -> Option<Interruption> {
        if self.session.state != super::State::Failed {
            return None;
        }
        let server = if let Some(p) = self.outgoing {
            Some(if self.session.sending {
                ServerLoss::Sending(p.peer, p.header)
            } else {
                ServerLoss::Queued(p.peer, p.header)
            })
        } else {
            self.incoming().map(|(a, h)| ServerLoss::Held(a, h))
        };
        Some(Interruption {
            client: self.channel.interruption(),
            server,
        })
    }
    /// A held operation and its remote endpoint.
    pub fn incoming(&self) -> Option<(Address, Header)> {
        self.order.map(|v| (v.peer, v.header))
    }
    /// Read the held command. This is non-consuming so that an interrupted
    /// hardware operation can resume before responding.
    pub fn order(&mut self) -> Result<Order<'_>> {
        self.active()?;
        let p = self.order.ok_or(Invalid::State)?;
        let bytes = self.inbox.as_mut().get(..p.len).ok_or(Invalid::Buffer)?;
        let msg = Message::parse(bytes).map_err(|_| Fault::Message)?;
        if msg.header != p.header {
            return Err(Fault::Message.into());
        }
        Order::parse(msg).map_err(|_| Fault::Message.into())
    }
    fn queue(&mut self, req: Incoming, len: usize, effect: Effect) -> ServerStep {
        let header = req.header.response();
        self.outgoing = Some(Pending {
            peer: req.peer,
            header,
            len,
            effect,
        });
        self.order = None;
        ServerStep::Queued(header)
    }
    /// Reply to the held operation. A successful filter install requires
    /// [`Self::respond_filters`] to include rule IDs or handle mappings.
    pub fn respond(&mut self, status: Status) -> Result<ServerStep> {
        self.active()?;
        let req = self.order.ok_or(Invalid::State)?;
        if matches!(req.header.id, wire::INSTALL | wire::EXTENDED) && status.is_ok() {
            return Err(Invalid::Message.into());
        }
        let n = wire::respond(self.outbox.as_mut(), req.header, status).map_err(encode)?;
        Ok(self.queue(req, n, Effect::None))
    }
    /// Reply to a filter installation with caller-assigned handles or rule IDs.
    /// Validate response capacity before committing hardware if rollback is expensive.
    pub fn respond_filters(&mut self, response: filter::Response<'_>) -> Result<ServerStep> {
        self.active()?;
        let req = self.order.ok_or(Invalid::State)?;
        if !matches!(req.header.id, wire::INSTALL | wire::EXTENDED) {
            return Err(Invalid::Message.into());
        }
        let n = response
            .write(self.outbox.as_mut(), req.header)
            .map_err(encode)?;
        Ok(self.queue(req, n, Effect::None))
    }
    /// Queue an endpoint status indication for the subscribed remote port.
    pub fn announce(&mut self, endpoints: Endpoints<'_>) -> Result<ServerStep> {
        self.active()?;
        if self.outgoing.is_some() || self.order.is_some() {
            return Err(Invalid::Busy.into());
        }
        let (peer, r) = self.session.subscription.ok_or(Invalid::State)?;
        if r.endpoints != Some(true) || self.session.state != super::State::Ready {
            return Err(Invalid::State.into());
        }
        let header = self.indications.indication(wire::ENDPOINTS);
        let len = control::announce(self.outbox.as_mut(), header.transaction, endpoints)
            .map_err(encode)?;
        self.outgoing = Some(Pending {
            peer,
            header,
            len,
            effect: Effect::None,
        });
        Ok(ServerStep::Queued(header))
    }
    /// Advance one host operation. Service registration and load completion
    /// are automatic. An [`Order`] remains held until explicitly answered.
    pub fn server<D: Datagram<Address = Address> + ?Sized>(
        &mut self,
        d: &mut D,
        h: &impl Diag,
    ) -> Result<ServerStep> {
        self.active()?;
        if self.channel.verify_transport(d.generation(), h).is_err() {
            self.disconnect(h);
            return Err(Error::Gone);
        }
        if let Some(p) = self.outgoing {
            let bytes = self.outbox.as_mut().get(..p.len).ok_or(Invalid::Buffer)?;
            let accepted = d.try_send_to(p.peer, bytes).map_err(|e| {
                self.lost(h, true);
                transport(e)
            })?;
            if !accepted {
                return Ok(ServerStep::Blocked);
            }
            self.outgoing = None;
            self.session.commit(h, p);
            return Ok(ServerStep::Sent(p.header));
        }
        if let Some(p) = self.order {
            return Ok(ServerStep::Order(p.header));
        }
        if let Some(peer) = self.session.offer() {
            let header = self.indications.indication(wire::COMPLETE);
            let len = wire::init::complete(self.outbox.as_mut(), header.transaction, Status::OK)
                .map_err(encode)?;
            self.outgoing = Some(Pending {
                peer,
                header,
                len,
                effect: Effect::Offered,
            });
            return Ok(ServerStep::Queued(header));
        }
        let dst = self.inbox.as_mut();
        let (peer, len) = match d.try_recv_from(dst) {
            Ok(Some(packet)) => packet,
            Ok(None) => return Ok(ServerStep::Idle),
            Err(e) => {
                self.disconnect(h);
                return Err(transport(e));
            }
        };
        if !peer.is_data() || peer.node != self.session.node {
            return Ok(ServerStep::Ignored);
        }
        let data = dst.get(..len).ok_or(Fault::Message)?;
        let msg = Message::parse(data).map_err(|_| Fault::Message)?;
        let header = msg.header;
        if header.kind != Kind::Request {
            return Ok(ServerStep::Ignored);
        }
        let req = Incoming { peer, header, len };
        let parsed = match header.id {
            wire::REGISTER => Registration::parse(msg).map(Effect::Register),
            wire::LOADED => wire::init::load_status(msg).map(Effect::Loaded),
            wire::CONFIG | wire::INSTALL | wire::EXTENDED | wire::NOTIFY => match Order::parse(msg)
            {
                Ok(_) => {
                    self.order = Some(req);
                    return Ok(ServerStep::Order(header));
                }
                Err(e) => Err(e),
            },
            _ => Err(qmi::ServiceError::Unexpected(header)),
        };
        let (status, effect) = match parsed {
            Ok(v) => (Status::OK, v),
            Err(qmi::ServiceError::Unexpected(_)) => {
                (Status::failure(code::NOT_SUPPORTED), Effect::None)
            }
            Err(_) => (Status::failure(code::MALFORMED_MSG), Effect::None),
        };
        let n = wire::respond(self.outbox.as_mut(), header, status).map_err(encode)?;
        Ok(self.queue(req, n, effect))
    }
}
