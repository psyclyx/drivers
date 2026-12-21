//! Partial service transitions at modem shutdown.
use super::{B, PEER, S, Service, State, begin, f, registration};
use hw::Kind;
use ipc::qmi::{Interrupted, Step};
use qcom_ipa::{
    Error, Fault,
    modem::{Interruption, Request, ServerLoss},
};
use qcom_ipa_model::modem::{Peer, connect};
use qmi::{
    Header, Message, Status,
    ipa::{
        self as wire, Init,
        control::{Clear, Config},
    },
};

#[test]
fn held_order_queued_response_and_ambiguous_publication_are_frozen() {
    for phase in 0..=3 {
        let s = f::system(&f::pipes());
        let (mut link, mut client, mut socket) = begin(&s);
        let key = link
            .begin(
                &s,
                Request::Clear(Clear::Enable {
                    id: 3,
                    sources: 1,
                    throttle: None,
                }),
            )
            .unwrap();
        assert_eq!(link.client(&mut client, &s, |_| {}), Ok(Step::Sent));
        let mut bytes = [0; 128];
        let length = Config {
            deaggregation: Some(true),
            ..Config::default()
        }
        .write(&mut bytes, 23)
        .unwrap();
        socket.post(PEER, &bytes[..length]).unwrap();
        let request = Header::request(23, wire::CONFIG);
        let reply = request.response();
        assert_eq!(link.server(&mut socket, &s), Ok(S::Order(request)));
        if phase != 0 {
            assert_eq!(link.respond(Status::OK), Ok(S::Queued(reply)));
        }
        let server = match phase {
            0 => ServerLoss::Held(PEER, request),
            1 => ServerLoss::Queued(PEER, reply),
            2 => {
                socket.fault = Some(Kind::Device);
                assert_eq!(link.server(&mut socket, &s), Err(Fault::Transport.into()));
                ServerLoss::Sending(PEER, reply)
            }
            _ => {
                client.gone_at = Some(client.accesses + 1);
                assert!(matches!(
                    s.run(link.finish(&mut client, &s, B, |_| {})),
                    Err(Error::Gone)
                ));
                ServerLoss::Queued(PEER, reply)
            }
        };
        if phase < 2 {
            link.disconnect(&s);
        }
        assert_eq!(link.state(), State::Failed);
        link.disconnect(&s);
        assert_eq!(
            link.interruption(),
            Some(Interruption {
                client: Some(Interrupted::Waiting(key)),
                server: Some(server)
            })
        );
        assert_eq!(link.subscription(), None);
        assert_eq!(link.remote(), None);
        assert!(link.loaded());
        assert_eq!(link.respond(Status::OK), Err(Error::Gone));
        assert!(matches!(link.order(), Err(Error::Gone)));
        assert_eq!(link.server(&mut socket, &s), Err(Error::Gone));
        assert_eq!(link.client(&mut client, &s, |_| {}), Err(Error::Gone));
        assert_eq!(s.run(link.wait(&s, B, |_| panic!())), Err(Error::Gone));
        let buffers = link.into_buffers();
        for buffer in [buffers.tx, buffers.rx, buffers.inbox, buffers.outbox] {
            assert!(buffer.iter().all(|&v| v == 0));
        }
    }
}

#[test]
fn failed_first_ready_notification_requires_a_new_registration() {
    let s = f::system(&f::pipes());
    let mut link = connect(PEER.node);
    let mut client = Peer::default();
    let mut socket = Service::new(4, 256);
    let init = Init {
        skip: Some(true),
        ..Init::default()
    };
    for boot in 0..2 {
        s.run(link.call(&mut client, &s, B, Request::Initialize(&init), |_| {}))
            .unwrap();
        assert_eq!(link.state(), State::Offering);
        assert_eq!(link.subscription(), None);
        socket.post(PEER, &registration(7)).unwrap();
        assert!(matches!(link.server(&mut socket, &s), Ok(S::Queued(_))));
        assert!(matches!(link.server(&mut socket, &s), Ok(S::Sent(_))));
        let S::Queued(header) = link.server(&mut socket, &s).unwrap() else {
            panic!()
        };
        assert_eq!(header.id, wire::COMPLETE);
        if boot == 0 {
            socket.fault = Some(Kind::Device);
            assert_eq!(link.server(&mut socket, &s), Err(Fault::Transport.into()));
            assert_eq!(
                link.interruption().unwrap().server,
                Some(ServerLoss::Sending(PEER, header))
            );
            socket.outgoing.clear();
            let previous = link.generation();
            link.reset(&s, PEER.node, true).unwrap();
            assert_ne!(previous, link.generation());
            assert_eq!(link.interruption(), None);
        } else {
            assert_eq!(link.server(&mut socket, &s), Ok(S::Sent(header)));
            assert_eq!(link.state(), State::Ready);
            assert_eq!(
                Message::parse(&socket.outgoing[1].1).unwrap().header,
                header
            );
        }
    }
}

#[test]
fn stale_server_publication_is_withheld_across_client_boot() {
    let s = f::system(&f::pipes());
    let mut link = connect(PEER.node);
    let mut client = ipc_model::Boot::new(Peer::default(), 7);
    let mut server = ipc_model::Boot::new(ipc_model::Socket::new(4, 128), 7);
    let key = link
        .begin(&s, Request::Initialize(&Init::default()))
        .unwrap();
    assert_eq!(link.client(&mut client, &s, |_| {}), Ok(Step::Sent));
    server.port.post(PEER, &registration(8)).unwrap();
    let header = Header::request(8, wire::REGISTER).response();
    assert_eq!(link.server(&mut server, &s), Ok(S::Queued(header)));
    server.generation = Some(8);
    assert_eq!(link.server(&mut server, &s), Err(Error::Gone));
    assert_eq!(server.port.outgoing.len(), 0);
    assert_eq!(link.state(), State::Failed);
    assert_eq!(
        link.interruption(),
        Some(Interruption {
            client: Some(Interrupted::Waiting(key)),
            server: Some(ServerLoss::Queued(PEER, header))
        })
    );
    link.reset(&s, PEER.node, false).unwrap();
    assert_eq!(link.server(&mut server, &s), Ok(S::Idle));
    assert_eq!(link.client(&mut client, &s, |_| {}), Err(Error::Gone));
    assert_eq!(link.state(), State::Failed);
}
