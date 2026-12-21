//! End-to-end QRTR client tests with real GLINK, SMEM and IPCC drivers.
//! This fixture supports a single service, single or batched replies
//! and explicit unsolicited datagrams. Use a fresh host for each scenario.
use hw::Kind;
use ipc::{Datagram, Packet};
use probe::Removal;
use qcom_glink_model::fixture::{self as glink, CAPACITY};
pub use qcom_glink_model::fixture::{Host, kind, sweep};
use qcom_qrtr::{Config, Controller as Router, Endpoint, Slot};
use qrtr::{Address, Command, Frame, Header, Kind as Type, Server, Service};
/// Synthetic remote endpoint used by post and server tests.
pub const PEER: Address = Address::new(5, 0x4042);
/// Synthetic local endpoint used by the fixture.
pub const LOCAL: Address = Address::new(1, 0x4000);
/// Expose a client packet port as a single-address datagram socket.
/// The fixture has already selected [`PEER`] during service discovery.
/// Use the real router's socket for multiple peers or spoofed messages.
pub struct Socket<P>(pub P);
impl<P: Packet> Datagram for Socket<P> {
    type Address = Address;
    type Error = P::Error;
    fn generation(&self) -> Option<u64> {
        self.0.generation()
    }
    fn try_send_to(&mut self, dest: Address, b: &[u8]) -> Result<bool, Self::Error> {
        assert_eq!(dest, PEER);
        self.0.try_send(b)
    }
    fn try_recv_from(&mut self, b: &mut [u8]) -> Result<Option<(Address, usize)>, Self::Error> {
        self.0.try_recv(b).map(|reply| reply.map(|n| (PEER, n)))
    }
}

fn frame(src: Address, dst: Address, ty: Type, payload: &[u8]) -> Vec<u8> {
    let mut bytes = vec![0; CAPACITY];
    let n = Header::new(ty, src, dst)
        .encode(&mut bytes, payload)
        .unwrap();
    bytes.truncate(n);
    bytes
}
fn control(s: &Host, cmd: Command) {
    glink::post(
        s,
        &frame(
            Address::control(PEER.node),
            Address::control(LOCAL.node),
            cmd.kind(),
            &cmd.bytes(),
        ),
    );
}
/// Inject unsolicited data from the remote service on an idle edge.
pub fn post(s: &Host, payload: &[u8]) {
    glink::post(s, &frame(PEER, LOCAL, Type::Data, payload));
}
/// Discover a service on the simulated edge and exercise a connected client.
/// The responder sees only datagrams sent to the registered address. It
/// returns an optional payload to be framed back to the host.
pub async fn exercise(
    s: &Host,
    plan: &Removal,
    service: Service,
    mut reply: impl FnMut(&[u8]) -> Option<Vec<u8>> + Send + 'static,
    run: impl AsyncFnOnce(&mut dyn Packet<Error = qcom_qrtr::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    batch(
        s,
        plan,
        service,
        move |data| reply(data).into_iter().collect(),
        run,
    )
    .await
}

fn respond(s: &Host, mut reply: impl FnMut(&[u8]) -> Vec<Vec<u8>> + Send + 'static) {
    s.with_device(|link, _| {
        link.peer.respond_many(move |_, raw| {
            let packet = Frame::parse(raw).unwrap();
            if packet.header.kind != Type::Data {
                return Vec::new();
            }
            assert_eq!(packet.header.source, LOCAL);
            assert_eq!(packet.header.destination, PEER);
            let replies = reply(packet.payload);
            // The remote application just consumed this datagram. Restore
            // router credit even when it intentionally sends no QMI response.
            let resume = packet.header.confirm.then(|| {
                frame(
                    PEER,
                    LOCAL,
                    Type::ResumeTx,
                    &Command::ResumeTx(PEER).bytes(),
                )
            });
            resume
                .into_iter()
                .chain(
                    replies
                        .into_iter()
                        .map(|response| frame(PEER, LOCAL, Type::Data, &response)),
                )
                .collect()
        });
    });
}

fn server_record(service: Service) -> Server {
    Server {
        service,
        address: PEER,
    }
}

async fn connect(
    s: &Host,
    router: &mut Router<'_, 4, 4>,
    transport: &mut (impl Packet + ?Sized),
    service: Service,
) -> Result<(), Kind> {
    if router.state() != qcom_qrtr::State::Online {
        control(s, Command::Hello);
        router.start(s, transport).await.map_err(kind)?;
    }
    control(s, Command::NewServer(server_record(service)));
    router
        .connect(s, transport, 0, service)
        .await
        .map_err(kind)?;
    Ok(())
}
/// Which remote identity is withdrawn during a test.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Restart {
    /// The service vanishes while the router edge remains online.
    Service,
    /// The node departs. A fresh HELLO must precede rediscovery.
    Peer,
    /// A new GLINK negotiation occurs without a QRTR withdrawal.
    Transport,
}
/// Stage of a client restart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// First connection.
    Before,
    /// A departure is queued on the original port. Poll the client once
    /// and verify that the driver observes removal. Return Ok on success.
    Removed,
    /// Fresh GLINK and QRTR port, observed by the stale client before
    /// rebind. A boot-aware client rejects this lease without traffic.
    Replaced,
    /// Fresh port with the same addresses after rediscovery.
    After,
}
impl Phase {
    /// Ask the stale client to detect a withdrawal or changed generation.
    pub const fn interrupted(self) -> bool {
        matches!(self, Self::Removed | Self::Replaced)
    }
}

/// Run a client before and after peer replacement. The GLINK intent is
/// reused for each datagram. Finish draining the responder's output before
/// returning from Before. The server factory receives false for the first
/// connection and true for the new one. Each request can produce a batch
/// of responses or indications, or none.
///
/// For service or peer withdrawal, GLINK stays connected and the
/// middle phase is [Phase::Removed]. For [Restart::Transport], the
/// middle phase is [Phase::Replaced] on a fresh generation.
pub async fn restart<F: FnMut(&[u8]) -> Vec<Vec<u8>> + Send + 'static>(
    s: &Host,
    plan: &Removal,
    service: Service,
    mode: Restart,
    mut serve: impl FnMut(bool) -> F,
    mut run: impl AsyncFnMut(Phase, &mut dyn Packet<Error = qcom_qrtr::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let (withdraw, expected) = match mode {
        Restart::Peer => (Command::Bye, qcom_qrtr::State::Stopped),
        Restart::Service => (
            Command::DelServer(server_record(service)),
            qcom_qrtr::State::Online,
        ),
        Restart::Transport => {
            return reboot(s, plan, service, serve, async |fresh, p| {
                if fresh {
                    run(Phase::Replaced, p).await?;
                    run(Phase::After, p).await
                } else {
                    run(Phase::Before, p).await
                }
            })
            .await;
        }
    };
    glink::exercise(s, plan, qrtr::CHANNEL, async move |transport| {
        let mut storage = vec![0; CAPACITY];
        let mut queue = [Slot::new(&mut storage)];
        let mut ep = [Endpoint::new(LOCAL.port, &mut queue)];
        let (mut rx, mut tx) = (vec![0; CAPACITY], vec![0; CAPACITY]);
        let mut router = Router::<4, 4>::new(&mut ep, &mut rx, &mut tx, Config::new(LOCAL.node))
            .map_err(kind)?;
        connect(s, &mut router, transport, service).await?;
        respond(s, serve(false));
        {
            let mut port = router.port(s, transport, 0).map_err(kind)?;
            run(Phase::Before, &mut port).await?;
            control(s, withdraw);
            run(Phase::Removed, &mut port).await?;
        }
        if plan.lost_reads() != 0 {
            return Err(Kind::Gone);
        }
        assert_eq!(router.lookup(service), None);
        assert_eq!(router.endpoint(0).map_err(kind)?.peer(), None);
        assert_eq!(router.state(), expected);
        connect(s, &mut router, transport, service).await?;
        respond(s, serve(true));
        run(
            Phase::After,
            &mut router.port(s, transport, 0).map_err(kind)?,
        )
        .await?;
        router.stop(s, transport).await.map_err(kind)
    })
    .await
}

/// Like [exercise] with any number of reply datagrams per request. Each
/// requires a separate host receive credit on the underlying GLINK.
pub async fn batch(
    s: &Host,
    plan: &Removal,
    service: Service,
    reply: impl FnMut(&[u8]) -> Vec<Vec<u8>> + Send + 'static,
    run: impl AsyncFnOnce(&mut dyn Packet<Error = qcom_qrtr::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    glink::exercise(s, plan, qrtr::CHANNEL, async move |transport| {
        let mut storage = vec![0; CAPACITY];
        let mut queue = [Slot::new(&mut storage)];
        let mut ep = [Endpoint::new(LOCAL.port, &mut queue)];
        let (mut rx, mut tx) = (vec![0; CAPACITY], vec![0; CAPACITY]);
        let mut router = Router::<4, 4>::new(&mut ep, &mut rx, &mut tx, Config::new(LOCAL.node))
            .map_err(kind)?;
        connect(s, &mut router, transport, service).await?;
        respond(s, reply);
        run(&mut router.port(s, transport, 0).map_err(kind)?).await?;
        router.stop(s, transport).await.map_err(kind)
    })
    .await
}

/// Most recent outgoing service payload, excluding router control traffic.
/// Call only on a healthy edge after a successful transmission.
pub fn latest(s: &Host) -> Vec<u8> {
    s.with_device(|m, _| {
        let frame = m
            .peer
            .received
            .iter()
            .rev()
            .find_map(|(_, bytes)| {
                let f = Frame::parse(bytes).ok()?;
                (f.header.kind == Type::Data).then_some(f)
            })
            .expect("missing QRTR data");
        assert_eq!(frame.header.source, LOCAL);
        assert_eq!(frame.header.destination, PEER);
        frame.payload.to_vec()
    })
}
/// Register a local service and exercise it through a multi-peer socket.
/// Submit requests with [`post`] and inspect successful replies with
/// [`latest`]. The edge includes GLINK, SMEM and IPCC.
pub async fn server(
    s: &Host,
    plan: &Removal,
    service: Service,
    run: impl AsyncFnOnce(
        &mut dyn Datagram<Address = Address, Error = qcom_qrtr::Error>,
    ) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let mut once = Some(run);
    server_boots(s, plan, service, false, async |_, port| {
        (once.take().expect("single boot"))(port).await
    })
    .await
}
/// Exercise a local service across a GLINK reboot on the same SMEM.
/// Both server and client addresses are reused. On the second visit
/// (`fresh` is true), first try the stale service state on the new socket,
/// then perform service-specific recovery before handling new requests.
pub async fn server_restart(
    s: &Host,
    plan: &Removal,
    service: Service,
    run: impl AsyncFnMut(
        bool,
        &mut dyn Datagram<Address = Address, Error = qcom_qrtr::Error>,
    ) -> Result<(), Kind>,
) -> Result<(), Kind> {
    server_boots(s, plan, service, true, run).await
}

async fn server_boots(
    s: &Host,
    plan: &Removal,
    service: Service,
    restart: bool,
    mut run: impl AsyncFnMut(
        bool,
        &mut dyn Datagram<Address = Address, Error = qcom_qrtr::Error>,
    ) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let mut storage = vec![0; CAPACITY];
    let mut queue = [Slot::new(&mut storage)];
    let mut ep = [Endpoint::new(LOCAL.port, &mut queue).serving(service)];
    let (mut rx, mut tx) = (vec![0; CAPACITY], vec![0; CAPACITY]);
    let mut router =
        Router::<4, 4>::new(&mut ep, &mut rx, &mut tx, Config::new(LOCAL.node)).map_err(kind)?;
    glink::boots(s, plan, qrtr::CHANNEL, restart, async |fresh, transport| {
        if fresh {
            assert!(matches!(
                router.socket(s, transport, 0),
                Err(qcom_qrtr::Error::Gone)
            ));
            router.after_reset(s);
        }
        control(s, Command::Hello);
        router.start(s, transport).await.map_err(kind)?;
        let mut socket = router.socket(s, transport, 0).map_err(kind)?;
        assert_eq!(socket.generation(), Some(1 + u64::from(fresh)));
        run(fresh, &mut socket).await?;
        if fresh || !restart {
            router.stop(s, transport).await.map_err(kind)?;
        }
        Ok(())
    })
    .await
}

/// Run a client twice, with a GLINK reboot between visits. Both the
/// router and SMEM backing survive, but discovery, FIFOs, intents and
/// application state are rebuilt. The first call (fresh = false) may
/// leave a response outstanding. The next call uses the same addresses
/// on a different transport generation. Retire old client state there.
pub async fn reboot<F: FnMut(&[u8]) -> Vec<Vec<u8>> + Send + 'static>(
    s: &Host,
    plan: &Removal,
    service: Service,
    mut serve: impl FnMut(bool) -> F,
    mut run: impl AsyncFnMut(bool, &mut dyn Packet<Error = qcom_qrtr::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let mut storage = vec![0; CAPACITY];
    let mut queue = [Slot::new(&mut storage)];
    let mut ep = [Endpoint::new(LOCAL.port, &mut queue)];
    let (mut rx, mut tx) = (vec![0; CAPACITY], vec![0; CAPACITY]);
    let mut router =
        Router::<4, 4>::new(&mut ep, &mut rx, &mut tx, Config::new(LOCAL.node)).map_err(kind)?;
    glink::restart(s, plan, qrtr::CHANNEL, async |fresh, transport| {
        if fresh {
            assert_eq!(router.pump(s, transport), Err(qcom_qrtr::Error::Gone));
            router.after_reset(s);
            assert_eq!(router.lookup(service), None);
        }
        connect(s, &mut router, transport, service).await?;
        respond(s, serve(fresh));
        let mut port = router.port(s, transport, 0).map_err(kind)?;
        assert_eq!(port.generation(), Some(1 + u64::from(fresh)));
        run(fresh, &mut port).await?;
        if fresh {
            router.stop(s, transport).await.map_err(kind)?;
        }
        Ok(())
    })
    .await
}
