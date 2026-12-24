//! The connected QMI client and host datagram service evolve independently.
#[path = "modem/bridge.rs"]
mod bridge;
mod common;
#[path = "modem/external.rs"]
mod external;
#[path = "modem/filters.rs"]
mod filters;
#[path = "modem/restart.rs"]
mod restart;
use common::{pending, stop};
use hw::{Bound, time::us};
use ipc::qmi::Step;
use ipc_model::Socket;
use qcom_gsi::Slot;
use qcom_ipa::{
    Buffer, Error, Fault, Invalid, Wait,
    modem::{self, Event, Order, Reply, Request, ServerStep as S, State},
};
use qcom_ipa_model::{
    fixture as f,
    modem::{Connection, PEER, Peer, connect, loaded, registration},
};
use qmi::{
    Builder, Header, Message, Status, code,
    ipa::{
        self as wire, Init, Ready,
        control::{self, Clear, Config, Endpoint, Endpoints},
        init, stats,
    },
};
use qrtr::Address;
const B: Bound = Bound::new(us(500), us(10));
type Service = Socket<Address>;
fn begin(s: &f::System) -> (Connection, Peer, Service) {
    let mut link = connect(PEER.node);
    let (client, socket) = s.run(qcom_ipa_model::modem::initialize(s, &mut link));
    (link, client, socket)
}
#[test]
fn memory_description_uses_restricted_sram_base_and_inclusive_limits() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let init = c.modem(3, Some(f::DOWN)).unwrap();
    assert_eq!(init.skip, Some(true));
    assert_eq!(init.destination, Some(u32::from(f::DOWN)));
    let headers = init.headers.unwrap();
    assert_eq!((headers.start, headers.end), (0x440, 0x47f));
    let routes = init.route_v4.unwrap();
    assert_eq!((routes.start, routes.end), (0x1e0, 2));
    assert_eq!(init.hashed_filter_v6, Some(0x2d0));
    assert_eq!(init.quota, Some(0x940));
    assert_eq!(init.drops_size, Some(64));
    assert_eq!(init.memory.unwrap().size, 128);
    assert_eq!(c.modem(3, Some(f::UP)), Err(Invalid::Direction.into()));
    assert_eq!(
        c.modem(3, Some(f::REMOTE_RX)),
        Err(Invalid::Endpoint.into())
    );
    assert_eq!(c.modem(0, None), Err(Invalid::Message.into()));
    let full = Init {
        compression: init.contexts,
        ..init
    };
    assert_eq!(
        full.write(&mut [0; modem::INIT_BYTES], 1),
        Ok(modem::INIT_BYTES)
    );
    let mut client = Peer::default();
    let mut link = connect(PEER.node);
    let result = s
        .run(link.call(&mut client, &s, B, Request::Initialize(&init), |_| {}))
        .unwrap();
    assert!(matches!(result, Reply::Initialized(Ready::OK)));
    assert_eq!(client.memory, Some(init));
    assert_eq!(link.state(), State::Offering);
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
#[test]
fn every_initialization_order_waits_for_all_three_and_the_final_send() {
    let s = f::system(&f::pipes());
    for order in [
        [0, 1, 2],
        [0, 2, 1],
        [1, 2, 0],
        [1, 0, 2],
        [2, 0, 1],
        [2, 1, 0],
    ] {
        let mut link = connect(PEER.node);
        let mut client = Peer::default();
        let mut socket = Service::new(8, 200);
        for i in order {
            if i == 0 {
                s.run(link.call(
                    &mut client,
                    &s,
                    B,
                    Request::Initialize(&Init::default()),
                    |_| {},
                ))
                .unwrap();
            } else {
                let before = (link.subscription(), link.loaded());
                let packet = if i == 1 {
                    registration(2)
                } else {
                    loaded(3, true)
                };
                let header = Message::parse(&packet).unwrap().header.response();
                assert!(socket.post(PEER, &packet).unwrap());
                assert_eq!(link.server(&mut socket, &s), Ok(S::Queued(header)));
                socket.busy = 1;
                assert_eq!(link.server(&mut socket, &s), Ok(S::Blocked));
                assert_eq!(before, (link.subscription(), link.loaded()));
                assert_eq!(link.server(&mut socket, &s), Ok(S::Sent(header)));
                let (peer, bytes) = socket.outgoing.pop_front().unwrap();
                assert_eq!(peer, PEER);
                let msg = Message::parse(&bytes).unwrap();
                assert_eq!(msg.header, header);
                assert!(msg.status().unwrap().is_ok());
            }
            assert_ne!(link.state(), State::Ready);
        }
        assert_eq!(link.state(), State::Offering);
        assert!(matches!(link.server(&mut socket, &s), Ok(S::Queued(_))));
        let header = link.outgoing().unwrap();
        socket.busy = 1;
        assert_eq!(link.server(&mut socket, &s), Ok(S::Blocked));
        assert_eq!(link.state(), State::Offering);
        assert_eq!(link.outgoing(), Some(header));
        assert_eq!(link.server(&mut socket, &s), Ok(S::Sent(header)));
        let (_, bytes) = socket.outgoing.pop_front().unwrap();
        assert_eq!(
            init::completion(Message::parse(&bytes).unwrap()),
            Ok(Status::OK)
        );
        assert_eq!(link.state(), State::Ready);
        assert_eq!(link.server(&mut socket, &s), Ok(S::Idle));
        assert_eq!(client.requests.len(), 1);
    }
}
#[test]
fn restart_retains_firmware_but_can_require_an_explicit_fresh_load() {
    let s = f::system(&f::pipes());
    let (mut link, mut client, mut socket) = begin(&s);
    assert_eq!(
        link.reset(&s, qrtr::BROADCAST, true),
        Err(Invalid::Target.into())
    );
    assert_eq!(link.state(), State::Ready);
    let init = Init {
        skip: Some(true),
        ..Init::default()
    };
    link.reset(&s, PEER.node, true).unwrap();
    assert_eq!(link.state(), State::Listening);
    assert!(link.loaded());
    assert_eq!(link.subscription(), None);
    s.run(link.call(&mut client, &s, B, Request::Initialize(&init), |_| {}))
        .unwrap();
    assert_eq!(link.state(), State::Ready);
    link.reset(&s, PEER.node, true).unwrap();
    client.ready = Some(Ready {
        pending: Some(true),
        ..Ready::OK
    });
    s.run(link.call(&mut client, &s, B, Request::Initialize(&init), |_| {}))
        .unwrap();
    // It says so on every boot, and announces no second load.
    assert_eq!(link.state(), State::Ready);
    assert!(socket.post(PEER, &registration(6)).unwrap());
    for _ in 0..4 {
        link.server(&mut socket, &s).unwrap();
    }
    let (_, bytes) = socket.outgoing.pop_back().unwrap();
    assert_eq!(
        init::completion(Message::parse(&bytes).unwrap()),
        Ok(Status::OK)
    );
    assert!(socket.post(PEER, &loaded(7, false)).unwrap());
    link.server(&mut socket, &s).unwrap();
    link.server(&mut socket, &s).unwrap();
    assert!(!link.loaded());
    assert_eq!(link.state(), State::Starting);
    assert!(socket.post(PEER, &loaded(8, true)).unwrap());
    s.run(link.wait(&s, B, |link| link.server(&mut socket, &s).map(|_| ())))
        .unwrap();
    assert_eq!(link.state(), State::Ready);
    link.reset(&s, PEER.node, false).unwrap();
    assert!(!link.loaded());
    s.run(link.call(&mut client, &s, B, Request::Initialize(&init), |_| {}))
        .unwrap();
    assert_eq!(link.state(), State::Offering);
}
#[test]
fn malformed_wrong_peer_or_duplicate_registrations_do_not_advance_the_session() {
    let s = f::system(&f::pipes());
    let (mut link, _, mut socket) = begin(&s);
    let initial = link.subscription();
    assert!(
        socket
            .post(Address::new(4, PEER.port), &registration(1))
            .unwrap()
    );
    assert_eq!(link.server(&mut socket, &s), Ok(S::Ignored));
    assert_eq!(link.subscription(), initial);
    let mut packet = registration(1);
    // The same field twice.
    let last = packet.len() - 4;
    packet[last] = 0x10;
    assert!(socket.post(PEER, &packet).unwrap());
    link.server(&mut socket, &s).unwrap();
    link.server(&mut socket, &s).unwrap();
    let (_, bytes) = socket.outgoing.pop_front().unwrap();
    assert_eq!(
        Message::parse(&bytes).unwrap().status(),
        Ok(Status::failure(code::MALFORMED_MSG))
    );
    assert_eq!(link.subscription(), initial);
    let mut bytes = [0; 24];
    let n = Builder::new(&mut bytes, Header::request(10, 65530))
        .unwrap()
        .finish()
        .unwrap();
    assert!(socket.post(PEER, &bytes[..n]).unwrap());
    link.server(&mut socket, &s).unwrap();
    link.server(&mut socket, &s).unwrap();
    let (_, reply) = socket.outgoing.pop_front().unwrap();
    assert_eq!(
        Message::parse(&reply).unwrap().status(),
        Ok(Status::failure(code::NOT_SUPPORTED))
    );
    assert!(socket.post(PEER, &registration(1)).unwrap());
    link.server(&mut socket, &s).unwrap();
    link.server(&mut socket, &s).unwrap();
    assert_eq!(link.server(&mut socket, &s), Ok(S::Idle));
    let owner = Address::new(PEER.node, 446);
    assert!(socket.post(owner, &registration(2)).unwrap());
    link.server(&mut socket, &s).unwrap();
    link.server(&mut socket, &s).unwrap();
    assert_eq!(link.subscription().unwrap().0, owner);
    assert!(matches!(
        link.server(&mut socket, &s),
        Ok(S::Queued(Header {
            id: wire::COMPLETE,
            ..
        }))
    ));
    link.server(&mut socket, &s).unwrap();
    assert_eq!(socket.outgoing.back().unwrap().0, owner);
}
#[test]
fn configuration_order_stays_held_until_response_and_announcement() {
    let s = f::system(&f::pipes());
    let (mut link, _, mut socket) = begin(&s);
    let config = Config {
        deaggregation: Some(true),
        frame: Some(16384),
        ..Config::default()
    };
    let mut packet = [0; 128];
    let n = config.write(&mut packet, 7).unwrap();
    assert!(socket.post(PEER, &packet[..n]).unwrap());
    let header = Header::request(7, wire::CONFIG);
    assert_eq!(link.server(&mut socket, &s), Ok(S::Order(header)));
    assert_eq!(link.incoming(), Some((PEER, header)));
    assert!(matches!(link.order().unwrap(),Order::Configure(got) if got==config));
    assert_eq!(link.server(&mut socket, &s), Ok(S::Order(header)));
    let endpoints = [Endpoint {
        id: 4,
        state: 2,
        kind: 1,
        interconnect: 1,
    }];
    let list = Endpoints::new(&endpoints);
    assert_eq!(link.announce(list), Err(Invalid::Busy.into()));
    assert_eq!(link.respond(Status::OK), Ok(S::Queued(header.response())));
    assert_eq!(link.announce(list), Err(Invalid::Busy.into()));
    assert!(link.incoming().is_none());
    assert_eq!(link.server(&mut socket, &s), Ok(S::Sent(header.response())));
    assert!(matches!(link.announce(list), Ok(S::Queued(_))));
    link.server(&mut socket, &s).unwrap();
    let (_, packet) = socket.outgoing.back().unwrap();
    assert_eq!(
        control::endpoints(Message::parse(packet).unwrap())
            .unwrap()
            .get(0),
        Some(endpoints[0])
    );
}
#[test]
fn stats_counters_quota_notifications_and_issued_clears() {
    let s = f::system(&f::pipes());
    let (mut link, mut client, _) = begin(&s);
    let rule = stats::Rule {
        index: 16,
        packets: u64::MAX - 1,
    };
    client.rules.push(rule);
    let quota = stats::Quota {
        mux: 19,
        megabytes: 600,
    };
    let item = [quota];
    let request = Request::Statistics(stats::Request::Quotas(stats::Quotas::new(&item)));
    assert!(matches!(
        s.run(link.call(&mut client, &s, B, request, |_| {})),
        Ok(Reply::Statistics(stats::Data::Ack))
    ));
    assert_eq!(client.quotas, item);
    let mut notice = [0; 32];
    let n = quota.indicate(&mut notice, 1).unwrap();
    client.inbox.push_back(notice[..n].to_vec());
    let mut seen = None;
    client.busy = 1;
    let request = Request::Statistics(stats::Request::Read(stats::Group::Rules, Some(true)));
    let reply = s
        .run(link.call(&mut client, &s, B, request, |e| {
            if let Event::Quota(q) = e {
                seen = Some(q);
            }
        }))
        .unwrap();
    let Reply::Statistics(stats::Data::Counters(c)) = reply else {
        panic!("counters")
    };
    assert_eq!(c.rules.unwrap().get(0), Some(rule));
    assert_eq!(client.rules, Vec::new());
    assert_eq!(seen, Some(quota));
    let clear = Clear::Enable {
        id: 4,
        sources: 8,
        throttle: Some(true),
    };
    assert!(matches!(
        s.run(link.call(&mut client, &s, B, Request::Clear(clear), |_| {})),
        Ok(Reply::Ack(wire::CLEAR))
    ));
    assert_eq!(client.clear, Some(clear));
    assert!(matches!(
        s.run(link.call(
            &mut client,
            &s,
            B,
            Request::Clear(Clear::Release(2)),
            |_| {}
        )),
        Err(Error::Device(Fault::Modem(code::MALFORMED_MSG)))
    ));
    assert_eq!(client.clear, Some(clear));
    s.run(link.call(
        &mut client,
        &s,
        B,
        Request::Clear(Clear::Release(4)),
        |_| {},
    ))
    .unwrap();
    assert_eq!(client.clear, None);
}
#[test]
fn no_reissue_after_cancellation_timeout_or_stale_reply() {
    let s = f::system(&f::pipes());
    let mut link = connect(PEER.node);
    let mut client = Peer {
        stalled: true,
        ..Peer::default()
    };
    let req = Init::default();
    assert_eq!(
        link.begin(&s, Request::Statistics(stats::Request::Stop)),
        Err(Invalid::State.into())
    );
    let header = link.begin(&s, Request::Initialize(&req)).unwrap();
    let mut stale = [0; 64];
    let n = Ready::OK
        .write(&mut stale, Header::request(159, wire::INIT))
        .unwrap();
    client.inbox.push_back(stale[..n].to_vec());
    pending(link.finish(&mut client, &s, B, |_| {}));
    assert_eq!(client.requests.len(), 1);
    assert!(matches!(
        s.run(link.finish(&mut client, &s, B, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Modem,
            ..
        })
    ));
    assert_eq!(link.pending(), Some(header));
    assert_eq!(
        link.begin(&s, Request::Initialize(&req)),
        Err(Invalid::Busy.into())
    );
    client.stalled = false;
    let mut notices = 0;
    s.run(link.finish(&mut client, &s, B, |e| {
        if matches!(e, Event::Other(_)) {
            notices += 1;
        }
    }))
    .unwrap();
    assert_eq!(notices, 1);
    assert_eq!(client.requests.len(), 1);
    assert!(link.pending().is_none());
    assert_eq!(link.state(), State::Starting);
    assert!(matches!(
        s.run(link.wait(&s, B, |_| Ok(()))),
        Err(Error::Timeout {
            waiting_for: Wait::Modem,
            ..
        })
    ));
}
#[test]
fn negative_or_bad_endpoint_reply_allows_explicit_retry() {
    let s = f::system(&f::pipes());
    let mut link = connect(PEER.node);
    let mut client = Peer {
        reject: Some(39),
        ..Peer::default()
    };
    let req = Init::default();
    let req = Request::Initialize(&req);
    assert!(matches!(
        s.run(link.call(&mut client, &s, B, req, |_| {})),
        Err(Error::Device(Fault::Modem(39)))
    ));
    assert!(link.remote().is_none());
    client.ready = Some(Ready {
        control: Some(32),
        ..Ready::OK
    });
    assert!(matches!(
        s.run(link.call(&mut client, &s, B, req, |_| {})),
        Err(Error::Device(Fault::Message))
    ));
    assert!(link.remote().is_none());
    s.run(link.call(&mut client, &s, B, req, |_| {})).unwrap();
    assert_eq!(link.remote(), Some(Ready::OK));
    assert_eq!(link.begin(&s, req), Err(Invalid::State.into()));
    let buffers = link.into_buffers();
    assert!(buffers.rx.len() >= modem::REPLY_BYTES);
}
fn removal(n: usize, server: bool) -> (usize, usize, qcom_ipa::Result<()>) {
    let s = f::system(&f::pipes());
    let mut link = connect(PEER.node);
    let mut socket = Service::new(10, 200);
    let mut client = Peer::default();
    if server {
        socket.vanish_at(n);
    } else {
        client.gone_at = Some(n);
    }
    assert!(socket.post(PEER, &registration(1)).unwrap());
    assert!(socket.post(PEER, &loaded(2, true)).unwrap());
    link.begin(&s, Request::Initialize(&Init::default()))
        .unwrap();
    let r = s
        .run_within(
            us(1000),
            link.wait(&s, B, |link| {
                if link.client(&mut client, &s, |_| {})? == Step::Reply {
                    link.complete(&s)?;
                }
                link.server(&mut socket, &s)?;
                Ok(())
            }),
        )
        .unwrap();
    (socket.accesses, client.accesses, r)
}
#[test]
fn either_service_removal_is_detected_at_every_access() {
    let (socket, client, r) = removal(usize::MAX, true);
    r.unwrap();
    assert_eq!((socket, client), (5, 6));
    for (count, server) in [(socket, true), (client, false)] {
        for k in 1..=count {
            assert_eq!(removal(k, server).2, Err(Error::Gone));
        }
    }
}
