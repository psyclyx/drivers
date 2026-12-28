//! QMI v01 modem reference peer for the IPA connected client port.
//! Use a second socket to inject unsolicited host-service requests.
use hw::Kind;
use ipc::Packet;
use qcom_ipa::modem::{self, Buffers, Link};
use qmi::{
    Message, ServiceResult, Status, code,
    ipa::{
        self as wire, Extended, Init, Ready, Registration,
        control::{Clear, Config},
        filter, stats,
    },
};
use std::collections::VecDeque;

/// Synthetic service address. The client socket and modem server need
/// only agree on the node ID.
pub const PEER: qrtr::Address = qrtr::Address { node: 2, port: 279 };
/// Backing storage used by the model's sample client.
pub type Connection = Link<Vec<u8>, Vec<u8>, Vec<u8>, Vec<u8>>;
/// Allocate buffers large enough for supported messages.
pub fn connect(node: u32) -> Connection {
    Link::new(
        node,
        Buffers {
            tx: vec![0; modem::SERVER_BYTES],
            rx: vec![0; modem::REPLY_BYTES],
            inbox: vec![0; modem::SERVER_BYTES],
            outbox: vec![0; modem::RESPONSE_BYTES],
        },
    )
    .unwrap()
}
/// Complete the two-sided handshake against a fresh peer. The registration
/// and ready indication are consumed here. Keep both ports to send more
/// messages through this session.
pub async fn initialize(
    s: &crate::fixture::System,
    link: &mut Connection,
) -> (Peer, ipc_model::Socket<qrtr::Address>) {
    use hw::{Bound, time::us};
    use ipc::qmi::Step;
    let mut client = Peer::default();
    let mut socket = ipc_model::Socket::new(10, 2048);
    assert!(socket.post(PEER, &registration(1)).unwrap());
    let req = Init {
        skip: Some(true),
        ..Init::default()
    };
    link.begin(s, modem::Request::Initialize(&req)).unwrap();
    link.wait(s, Bound::new(us(500), us(10)), |link| {
        if link.client(&mut client, s, |_| {})? == Step::Reply {
            link.complete(s)?;
        }
        link.server(&mut socket, s)?;
        Ok(())
    })
    .await
    .unwrap();
    assert_eq!(link.state(), modem::State::Ready);
    assert_eq!(socket.outgoing.len(), 2);
    socket.outgoing.clear();
    (client, socket)
}
/// Make a register-indications request for initialization and endpoint changes.
pub fn registration(txn: u16) -> Vec<u8> {
    let mut bytes = vec![0; 64];
    let len = Registration {
        complete: Some(true),
        endpoints: Some(true),
        ..Registration::default()
    }
    .write(&mut bytes, txn)
    .unwrap();
    bytes.truncate(len);
    bytes
}
/// Make a microcontroller load acknowledgement.
pub fn loaded(txn: u16, ready: bool) -> Vec<u8> {
    let mut bytes = vec![0; 64];
    let len = wire::init::loaded(&mut bytes, txn, ready).unwrap();
    bytes.truncate(len);
    bytes
}
/// One connected remote service with configurable state and reliability.
#[derive(Default)]
pub struct Peer {
    /// Override the next initialization result.
    pub ready: Option<Ready>,
    /// Most recently accepted memory description.
    pub memory: Option<Init>,
    /// The same with the fields of IPA 5.5 firmware.
    pub description: Option<Extended>,
    /// Last accepted peripheral configuration.
    pub config: Option<Config>,
    /// Outstanding forced clear.
    pub clear: Option<Clear>,
    /// Rule counters returned by the next statistics read.
    pub rules: Vec<stats::Rule>,
    /// Last set of per-network quotas.
    pub quotas: Vec<stats::Quota>,
    /// All remote commands, in order.
    pub requests: Vec<Vec<u8>>,
    /// Pending notifications and responses.
    pub inbox: VecDeque<Vec<u8>>,
    /// Refuse this many send attempts.
    pub busy: usize,
    /// Pause delivery of responses.
    pub stalled: bool,
    /// Reject a command with a specific QMI error.
    pub reject: Option<u16>,
    /// Host I/O count used to drive removal.
    pub accesses: usize,
    /// Lose the endpoint starting at this one-based access.
    pub gone_at: Option<usize>,
}
impl Peer {
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone_at.is_some_and(|n| n <= self.accesses) {
            return Err(Kind::Gone);
        }
        Ok(())
    }
    /// Emit a complete modem response, also usable behind a real GLINK peer.
    pub fn answer(&mut self, bytes: &[u8]) -> ServiceResult<Vec<u8>> {
        let msg = Message::parse(bytes)?;
        self.requests.push(bytes.to_vec());
        let mut dst = vec![0; modem::REPLY_BYTES];
        let n = if let Some(e) = self.reject.take() {
            wire::respond(&mut dst, msg.header, Status::failure(e))?
        } else {
            self.process(msg, &mut dst)?
        };
        dst.truncate(n);
        Ok(dst)
    }
    fn process(&mut self, msg: Message<'_>, dst: &mut [u8]) -> ServiceResult<usize> {
        let h = msg.header;
        let mut status = Status::OK;
        match h.id {
            wire::INIT => {
                let all = Extended::parse(msg)?;
                let m = all.init;
                let r = self.ready.take().unwrap_or(Ready::OK);
                if r.status.is_ok() {
                    self.memory = Some(m);
                    self.description = Some(all);
                }
                return r.write(dst, h);
            }
            wire::CONFIG => self.config = Some(Config::parse(msg)?),
            wire::CLEAR | wire::RELEASE => match (self.clear, Clear::parse(msg)?) {
                (None, c @ Clear::Enable { .. }) => self.clear = Some(c),
                (Some(Clear::Enable { id, .. }), Clear::Release(k)) if k == id => self.clear = None,
                _ => status = Status::failure(code::MALFORMED_MSG),
            },
            wire::STATS
            | wire::STOP
            | wire::CLIENTS
            | wire::ENABLE_CLIENTS
            | wire::QUOTA
            | wire::APN => {
                use stats::{Data, Request as R};
                let mut zero = false;
                let data = match R::parse(msg)? {
                    R::Read(group, reset) => {
                        zero = reset == Some(true);
                        Data::Counters(stats::Counters {
                            group: Some(group),
                            rules: (group == stats::Group::Rules)
                                .then(|| stats::Rules::new(&self.rules)),
                            ..stats::Counters::default()
                        })
                    }
                    R::Networks(_) => Data::Networks(None),
                    R::Clients { .. } => Data::Clients(None),
                    R::Quotas(list) => {
                        self.quotas = list.iter().collect();
                        Data::Ack
                    }
                    R::Stop => {
                        self.quotas.clear();
                        Data::Ack
                    }
                    R::Enable(_) => Data::Ack,
                };
                let n = stats::Response { status, data }.write(dst, h)?;
                if zero {
                    self.rules.clear();
                }
                return Ok(n);
            }
            wire::NOTIFY => {
                filter::Installed::parse(msg)?;
            }
            wire::FIREWALL => {
                filter::Firewall::parse(msg)?;
            }
            wire::REMOVE => {
                filter::Remove::parse(msg)?;
            }
            wire::INSTALL | wire::EXTENDED => {
                filter::Install::parse(msg)?;
            }
            wire::ADD => {
                filter::Add::parse(msg)?;
            }
            _ => status = Status::failure(code::NOT_SUPPORTED),
        }
        wire::respond(dst, h, status)
    }
}
impl Packet for Peer {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.busy > 0 {
            self.busy -= 1;
            return Ok(false);
        }
        let reply = self.answer(bytes).map_err(|_| Kind::Device)?;
        self.inbox.push_back(reply);
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        if self.stalled {
            return Ok(None);
        }
        let Some(packet) = self.inbox.front() else {
            return Ok(None);
        };
        let n = packet.len();
        dst.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(packet);
        self.inbox.pop_front();
        Ok(Some(n))
    }
}

/// SMP2P peer with a one-shot fault at a selected update boundary.
#[derive(Default)]
pub struct Signals {
    /// Pending inbound edges.
    pub edges: u32,
    /// Local output level.
    pub local: u32,
    /// Recorded updates, including redundant writes.
    pub writes: Vec<(u32, u32)>,
    /// Fail once at this one-based write attempt.
    pub fail_at: Option<usize>,
}
impl ipc::Signals for Signals {
    type Error = Kind;
    fn take<H: hw::Hal + ?Sized>(&mut self, _: &H) -> impl Future<Output = Result<u32, Kind>> {
        core::future::ready(Ok(core::mem::take(&mut self.edges)))
    }
    fn update<B: hw::Barrier + ?Sized>(
        &mut self,
        _: &B,
        mask: u32,
        value: u32,
    ) -> Result<u32, Kind> {
        self.writes.push((mask, value));
        if self.fail_at == Some(self.writes.len()) {
            self.fail_at = None;
            return Err(Kind::Device);
        }
        self.local = (self.local & !mask) | (value & mask);
        Ok(self.local)
    }
}
