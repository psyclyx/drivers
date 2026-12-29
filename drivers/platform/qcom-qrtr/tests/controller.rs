//! Service directory, client and server traffic, remote reset.
use hw::{Bound, NopHal, time::ms};
use ipc::{Datagram, Packet};
use qcom_qrtr::{
    Address, Config, Controller, Endpoint, Error, Event, Fault, Invalid, Service, Slot, State,
    Timeouts, Wait,
};
use qcom_qrtr_model::Model;
use qrtr::{Command, Frame, Header, Kind, Version};
use sim::{DMA_BASE, FlatRegs, Sim};
const CLIENT: u32 = 0x4001;
const SERVER: u32 = 0x4002;
const QUERY: Service = Service { id: 3, instance: 1 };
const SERVICE: Service = Service {
    id: 4,
    instance: 0x0102,
};
const PEER: Address = Address::new(9, 32);
const LOCAL: Address = Address::new(1, SERVER);
const BOUND: Bound = Bound::new(ms(16), ms(1));
fn config() -> Config {
    Config {
        timeouts: Timeouts {
            hello: BOUND,
            service: BOUND,
            stop: BOUND,
        },
        ..Config::new(1)
    }
}
macro_rules! with_router {
    ($ctrl:ident,$model:ident,$sim:ident,$cfg:expr) => {
        let mut client = [0; 64];
        let mut a = [0; 64];
        let mut b = [0; 64];
        let mut cslots = [Slot::new(&mut client)];
        let mut sslots = [Slot::new(&mut a), Slot::new(&mut b)];
        let mut eps = [
            Endpoint::new(CLIENT, &mut cslots),
            Endpoint::new(SERVER, &mut sslots).serving(SERVICE),
        ];
        let (mut rx, mut tx) = ([0; 144], [0; 144]);
        let mut $ctrl = Controller::<2, 2>::new(&mut eps, &mut rx, &mut tx, $cfg).unwrap();
        let mut $model = Model::new(1, 9);
        let $sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    };
}
#[test]
fn hello_lookup_and_ordered_shutdown() {
    with_router!(router, model, sim, config());
    let service = model.register(QUERY, PEER.port);
    assert_eq!(model.received.len(), 0);
    sim.run(router.start(&sim, &mut model)).unwrap();
    assert_eq!(router.state(), State::Online);
    assert_eq!(router.remote(), Some(9));
    assert_eq!(model.received_control(0), Command::Hello);
    let record = qrtr::Server {
        address: LOCAL,
        service: SERVICE,
    };
    assert_eq!(model.received_control(1), Command::NewServer(record));
    assert_eq!(
        sim.run(router.connect(&sim, &mut model, 0, QUERY)),
        Ok(PEER)
    );
    assert_eq!(router.servers().collect::<Vec<_>>(), vec![service]);
    assert_eq!(router.lookup(Service { id: 0, instance: 0 }), Some(PEER));
    model.echo = true;
    {
        let mut port = router.port(&sim, &mut model, 0).unwrap();
        assert_eq!(port.try_send(b"request"), Ok(true));
        assert_eq!(
            port.try_recv(&mut [0; 6]),
            Err(Error::Invalid(Invalid::Length))
        );
        let mut out = [0; 8];
        assert_eq!(port.try_recv(&mut out), Ok(Some(7)));
        assert_eq!(&out[..7], b"request");
    }
    assert_eq!(router.outstanding(PEER), 1);
    sim.run(router.stop(&sim, &mut model)).unwrap();
    assert_eq!(router.state(), State::Stopped);
    let start = model.received.len() - 4;
    let controls = (start..start + 4)
        .map(|i| model.received_control(i))
        .collect::<Vec<_>>();
    assert_eq!(
        controls,
        [
            Command::DelServer(record),
            Command::DelClient(Address::new(1, CLIENT)),
            Command::DelClient(LOCAL),
            Command::Bye
        ]
    );
    assert_eq!(router.outstanding(PEER), 0);
    assert!(router.lookup(QUERY).is_none());
}
#[test]
fn flow_windows_shared_by_destination() {
    with_router!(router, m, s, config());
    s.run(router.start(&s, &mut m)).unwrap();
    m.resume = false;
    for n in 1..=10 {
        assert!(router.send_to(&mut m, n % 2, PEER, b"x").unwrap());
        let frame = Frame::parse(m.received.last().unwrap()).unwrap();
        assert_eq!(frame.header.confirm, n == 5);
        assert_eq!(router.outstanding(PEER) as usize, n);
    }
    assert_eq!(router.send_to(&mut m, 1, PEER, b"x"), Ok(false));
    let other = Address::new(9, 33);
    m.blocked = true;
    assert_eq!(router.send_to(&mut m, 0, other, b"try"), Ok(false));
    assert_eq!(router.outstanding(other), 0);
    m.blocked = false;
    assert!(router.send_to(&mut m, 0, other, b"ok").unwrap());
    assert!(
        router
            .send_to(&mut m, 0, Address::new(9, 34), b"confirm")
            .unwrap()
    );
    assert!(
        Frame::parse(m.received.last().unwrap())
            .unwrap()
            .header
            .confirm
    );
    m.control(Command::ResumeTx(PEER));
    router.pump(&s, &mut m).unwrap();
    assert_eq!(router.outstanding(PEER), 0);
    assert_eq!(router.outstanding(other), 1);
    assert!(router.send_to(&mut m, 0, PEER, b"ok").unwrap());
}
#[test]
fn compact_server_and_deferred_ack() {
    with_router!(
        ctrl,
        m,
        s,
        Config {
            version: Version::V2,
            ..config()
        }
    );
    m.version = Version::V2;
    s.run(ctrl.start(&s, &mut m)).unwrap();
    m.data(PEER, SERVER, true, b"one");
    let other = Address::new(8, 9);
    m.data(other, SERVER, false, b"two");
    m.data(PEER, SERVER, false, b"three");
    assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Data(1)));
    ctrl.pump(&s, &mut m).unwrap();
    assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Full(1)));
    assert_eq!(ctrl.endpoint(1).unwrap().peek(), Some((PEER, 3)));
    assert_eq!(
        ctrl.recv_from(1, &mut [0; 1]),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Full(1)));
    assert_eq!(m.received.len(), 2);
    let mut buf = [0; 8];
    assert_eq!(ctrl.recv_from(1, &mut buf), Ok(Some((PEER, 3))));
    m.blocked = true;
    assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Blocked));
    m.blocked = false;
    assert_eq!(
        ctrl.pump(&s, &mut m),
        Ok(Event::Sent(Command::ResumeTx(LOCAL)))
    );
    let f = Frame::parse(&m.received[2]).unwrap();
    assert_eq!(f.header.source, LOCAL);
    assert_eq!(f.header.destination, PEER);
    assert_eq!(f.header.version, Version::V2);
    let mut server = ctrl.socket(&s, &mut m, 1).unwrap();
    assert_eq!(
        Datagram::try_recv_from(&mut server, &mut buf),
        Ok(Some((other, 3)))
    );
    assert_eq!(&buf[..3], b"two");
    assert_eq!(Datagram::try_send_to(&mut server, other, b"ok"), Ok(true));
    assert_eq!(server.try_recv_from(&mut buf), Ok(Some((PEER, 5))));
    assert_eq!(&buf[..5], b"three");
    let response = Frame::parse(&m.received[3]).unwrap();
    assert_eq!(response.header.destination, other);
}
#[test]
fn remote_restart_and_stale_packets() {
    with_router!(ctrl, m, s, config());
    let server = m.register(QUERY, PEER.port);
    s.run(ctrl.start(&s, &mut m)).unwrap();
    s.run(ctrl.connect(&s, &mut m, 0, QUERY)).unwrap();
    m.data(PEER, CLIENT, false, b"stale");
    m.data(Address::new(8, 5), CLIENT, false, b"wrong");
    m.control(Command::DelServer(server));
    m.data(PEER, CLIENT, false, b"late");
    ctrl.pump(&s, &mut m).unwrap();
    assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Ignored));
    let mut port = ctrl.port(&s, &mut m, 0).unwrap();
    assert_eq!(port.try_recv(&mut [0; 8]), Err(Error::Gone));
    assert_eq!(ctrl.endpoint(0).unwrap().pending(), 0);
    assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Ignored));
    assert!(ctrl.lookup(QUERY).is_none());
    m.control(Command::NewServer(server));
    s.run(ctrl.connect(&s, &mut m, 0, QUERY)).unwrap();
    m.control(Command::Bye);
    let mut port = ctrl.port(&s, &mut m, 0).unwrap();
    assert_eq!(port.try_send(b"expired"), Err(Error::Gone));
    assert_eq!(ctrl.state(), State::Stopped);
    s.run(ctrl.start(&s, &mut m)).unwrap();
    assert_eq!(s.run(ctrl.connect(&s, &mut m, 0, QUERY)), Ok(PEER));
}
#[test]
fn processor_removal_compacts_receive_queue() {
    with_router!(ctrl, m, s, config());
    s.run(ctrl.start(&s, &mut m)).unwrap();
    let gone = Address::new(4, 4);
    m.data(PEER, SERVER, false, b"consumed");
    m.data(gone, SERVER, true, b"gone");
    m.data(PEER, SERVER, false, b"next");
    ctrl.pump(&s, &mut m).unwrap();
    ctrl.pump(&s, &mut m).unwrap();
    ctrl.recv_from(1, &mut [0; 8]).unwrap();
    ctrl.pump(&s, &mut m).unwrap();
    m.control(Command::DelProc(4));
    ctrl.pump(&s, &mut m).unwrap();
    let mut buf = [0; 8];
    assert_eq!(ctrl.recv_from(1, &mut buf), Ok(Some((PEER, 4))));
    assert_eq!(&buf[..4], b"next");
    assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Idle));
}
#[test]
fn timeouts_and_faults() {
    with_router!(ctrl, m, s, config());
    m.respond = false;
    assert!(matches!(
        s.run(ctrl.start(&s, &mut m)),
        Err(Error::Timeout {
            waiting_for: Wait::Hello,
            ..
        })
    ));
    ctrl.after_reset(&s);
    m.respond = true;
    s.run(ctrl.start(&s, &mut m)).unwrap();
    assert!(matches!(
        s.run(ctrl.connect(&s, &mut m, 0, QUERY)),
        Err(Error::Timeout {
            waiting_for: Wait::Service,
            ..
        })
    ));
    m.blocked = true;
    assert!(matches!(
        s.run(ctrl.stop(&s, &mut m)),
        Err(Error::Timeout {
            waiting_for: Wait::Shutdown,
            ..
        })
    ));
    m.fault = Some(hw::Kind::Gone);
    assert_eq!(ctrl.pump(&s, &mut m), Err(Error::Gone));
    ctrl.after_reset(&s);
    m.fault = None;
    m.blocked = false;
    s.run(ctrl.start(&s, &mut m)).unwrap();
    m.outgoing.push_back(vec![1; 4]);
    assert_eq!(
        ctrl.pump(&s, &mut m),
        Err(Error::Device(Fault::Frame(qrtr::Error::Short)))
    );
    m.control(Command::DelClient(Address::new(3, 7)));
    assert_eq!(ctrl.pump(&s, &mut m), Err(Error::Device(Fault::Route)));
    m.data(PEER, SERVER, true, &[0; 65]);
    assert_eq!(ctrl.pump(&s, &mut m), Err(Error::Device(Fault::Overflow)));
    assert_eq!(
        ctrl.pump(&s, &mut m),
        Ok(Event::Sent(Command::ResumeTx(LOCAL)))
    );
    m.post(
        Header::new(Kind::Data, PEER, Address::new(3, 6)),
        b"unrelated",
    );
    assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Ignored));
}
#[test]
fn servers_of_bridged_nodes() {
    with_router!(ctrl, m, s, config());
    s.run(ctrl.start(&s, &mut m)).unwrap();
    let far = qrtr::Server {
        service: QUERY,
        address: Address::new(4, 7),
    };
    let near = qrtr::Server {
        service: Service { id: 9, instance: 0 },
        address: PEER,
    };
    let mut ends = [
        Command::DelServer(far),
        Command::DelProc(far.address.node),
        Command::Bye,
    ]
    .into_iter();
    m.control(Command::NewServer(near));
    ctrl.pump(&s, &mut m).unwrap();
    for _ in 0..3 {
        m.control(Command::NewServer(far));
        assert_eq!(
            ctrl.pump(&s, &mut m),
            Ok(Event::Received(Command::NewServer(far)))
        );
        assert_eq!(ctrl.lookup(QUERY), Some(far.address));
        ctrl.bind(0, far.address).unwrap();
        assert!(ctrl.send_to(&mut m, 0, far.address, b"ask").unwrap());
        let sent = Frame::parse(m.received.last().unwrap()).unwrap();
        assert_eq!(sent.header.destination, far.address);
        m.data(far.address, CLIENT, false, b"answer");
        assert_eq!(ctrl.pump(&s, &mut m), Ok(Event::Data(0)));
        let mut b = [0; 8];
        assert_eq!(ctrl.recv_from(0, &mut b), Ok(Some((far.address, 6))));
        m.control(ends.next().unwrap());
        ctrl.pump(&s, &mut m).unwrap();
        assert_eq!(ctrl.lookup(QUERY), None);
        assert_eq!(ctrl.outstanding(far.address), 0);
        assert_eq!(ctrl.endpoint(0).unwrap().peer(), None);
    }
    // Everything behind the peer goes with it.
    assert_eq!(ctrl.servers().count(), 0);
}
#[test]
fn servers_cannot_claim_our_node() {
    for node in [1, qrtr::BROADCAST] {
        with_router!(ctrl, m, s, config());
        s.run(ctrl.start(&s, &mut m)).unwrap();
        m.control(Command::NewServer(qrtr::Server {
            service: QUERY,
            address: Address::new(node, 7),
        }));
        assert_eq!(ctrl.pump(&s, &mut m), Err(Error::Device(Fault::Route)));
        assert_eq!(ctrl.servers().count(), 0);
    }
}
#[test]
fn capacity_and_replacement() {
    with_router!(ctrl, m, s, config());
    s.run(ctrl.start(&s, &mut m)).unwrap();
    let mut a = m.register(QUERY, PEER.port);
    m.control(Command::NewServer(a));
    ctrl.pump(&s, &mut m).unwrap();
    ctrl.bind(0, PEER).unwrap();
    for id in 1..4 {
        a.service.id = id;
        m.control(Command::NewServer(a));
        ctrl.pump(&s, &mut m).unwrap();
        assert_eq!(ctrl.servers().count(), 1);
    }
    assert_eq!(ctrl.endpoint(0).unwrap().peer(), None);
    a.address.port += 1;
    m.control(Command::NewServer(a));
    ctrl.pump(&s, &mut m).unwrap();
    a.address.port += 1;
    m.control(Command::NewServer(a));
    assert_eq!(ctrl.pump(&s, &mut m), Err(Error::Device(Fault::Directory)));
}
#[test]
fn futures() {
    with_router!(ctrl, m, _sim, config());
    let h = NopHal::new();
    {
        let f = ctrl.start(&h, &mut m);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = ctrl.connect(&h, &mut m, 0, QUERY);
        hw::testing::assert_send(&f);
        println!("connect {}", size_of_val(&f));
    }
    {
        let f = ctrl.stop(&h, &mut m);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn router_rejects_other_boot_before_using_cached_peer_or_confirmations() {
    use ipc_model::Boot;
    with_router!(c, model, sim, config());
    model.register(QUERY, PEER.port);
    let mut boot = Boot::new(model, 7);
    sim.run(c.start(&sim, &mut boot)).unwrap();
    sim.run(c.connect(&sim, &mut boot, 0, QUERY)).unwrap();
    let mut p = c.port(&sim, &mut boot, 0).unwrap();
    assert_eq!(p.generation(), Some(7));
    assert!(p.try_send(b"first").unwrap());
    assert_eq!(c.socket(&sim, &mut boot, 1).unwrap().generation(), Some(7));
    let sent = boot.port.received.len();
    for other in [None, Some(8)] {
        boot.generation = other;
        assert_eq!(
            sim.run(c.connect(&sim, &mut boot, 0, QUERY)),
            Err(Error::Gone)
        );
        assert_eq!(c.pump(&sim, &mut boot), Err(Error::Gone));
        assert!(matches!(c.port(&sim, &mut boot, 0), Err(Error::Gone)));
        assert!(matches!(c.socket(&sim, &mut boot, 1), Err(Error::Gone)));
        assert_eq!(c.send_to(&mut boot, 0, PEER, b"stale"), Err(Error::Gone));
        assert_eq!(boot.port.received.len(), sent);
        assert_eq!(c.outstanding(PEER), 1);
    }
    c.after_reset(&sim);
    assert_eq!(c.outstanding(PEER), 0);
    assert_eq!(c.lookup(QUERY), None);
    boot.port = Model::new(1, 9);
    boot.port.register(QUERY, PEER.port);
    sim.run(c.start(&sim, &mut boot)).unwrap();
    sim.run(c.connect(&sim, &mut boot, 0, QUERY)).unwrap();
    assert_eq!(c.port(&sim, &mut boot, 0).unwrap().generation(), Some(8));
}
