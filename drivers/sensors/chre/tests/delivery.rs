//! Reliable message scheduling, duplicate cache and endpoint handling.
mod common;
use chre::{
    Code, Controller, Error, Fault, Key, Message, Notice, State, Step,
    session::{Session, State as SessionState},
    wire::{
        CloseSocket, Delivery, EndpointId, LeCoc, Nanoapp, OpenSession, Reason, SessionClosed,
        SessionMessage, Socket,
    },
};
use chre_model::Model;
use common::{CLIENT, CONFIG, Memory, reject};
use hw::{NopHal, time::ms};
use sim::{DMA_BASE, FlatRegs, Sim};

fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn ready(memory: &mut Memory) -> Controller<'_> {
    let mut c = memory.attach();
    c.start(&NopHal).unwrap();
    c
}
fn reliable(sequence: u32) -> Message<'static> {
    Message::Nanoapp(Nanoapp {
        sequence,
        reliable: true,
        ..Nanoapp::new(123, 4, 7, b"data")
    })
}
fn receipt(peer: &Model, index: usize) -> Code {
    let Message::Delivery(d) = peer.request(index).message else {
        panic!()
    };
    d.code
}
#[test]
fn lost_and_transient_statuses_reuse_exact_bytes() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.inject(
        CLIENT,
        Message::Delivery(Delivery {
            sequence: 7,
            code: Code::OK,
        }),
    )
    .unwrap();
    peer.drop_status = 1;
    peer.status = Some(Code::TRANSIENT);
    let mut stale = Vec::new();
    let answer = s
        .run(c.execute(&mut peer, &s, reliable(8), &mut |notice| {
            let Notice::Unmatched(envelope) = notice else {
                panic!()
            };
            let Message::Delivery(d) = envelope.message else {
                panic!()
            };
            stale.push(d.sequence);
            Code::OK
        }))
        .unwrap();
    assert!(matches!(answer,Message::Delivery(d) if d.sequence==8&&d.code==Code::OK));
    assert_eq!(peer.sent.len(), 3);
    assert_eq!(peer.sent[0], peer.sent[1]);
    assert_eq!(peer.sent[1], peer.sent[2]);
    assert_eq!(stale, [7]);
    assert_eq!(c.state(), State::Running);
}
#[test]
fn retry_limit_and_expired_abandonment() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.drop_status = usize::MAX;
    c.begin(&s, reliable(2)).unwrap();
    assert_eq!(c.advance(&mut peer, &s, &mut reject), Ok(Step::Sent));
    assert!(c.abandon_delivery(&s).is_err());
    assert!(matches!(
        s.run(c.finish(&mut peer, &s, &mut reject)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(peer.sent.len(), usize::from(CONFIG.retries.attempts));
    assert_eq!(c.pending(), Some(Key::Delivery(2)));
    s.advance(ms(100));
    assert_eq!(c.advance(&mut peer, &s, &mut reject), Ok(Step::Idle));
    c.abandon_delivery(&s).unwrap();
    assert_eq!(c.state(), State::Running);
    peer.inject(
        0,
        Message::Delivery(Delivery {
            sequence: 2,
            code: Code::OK,
        }),
    )
    .unwrap();
    let mut delayed = Vec::new();
    c.advance(&mut peer, &s, &mut |notice| {
        let Notice::Unmatched(envelope) = notice else {
            panic!()
        };
        let Message::Delivery(d) = envelope.message else {
            panic!()
        };
        delayed.push(d.sequence);
        Code::OK
    })
    .unwrap();
    assert_eq!(delayed, [2]);
}
#[test]
fn duplicate_status_survives_backpressure_and_expires() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    for _ in 0..3 {
        peer.inject(0, reliable(12)).unwrap();
    }
    let mut count = 0;
    let mut accept = |notice: Notice<'_>| {
        assert!(matches!(notice, Notice::Incoming(_)));
        count += 1;
        Code::OK
    };
    assert_eq!(c.advance(&mut peer, &s, &mut accept), Ok(Step::Received));
    assert!(c.needs_ack());
    assert!(c.stop(&s).is_err());
    peer.cfg.busy = 1;
    assert_eq!(c.advance(&mut peer, &s, &mut accept), Ok(Step::Blocked));
    assert_eq!(
        c.advance(&mut peer, &s, &mut accept),
        Ok(Step::Acknowledged)
    );
    assert_eq!(c.advance(&mut peer, &s, &mut accept), Ok(Step::Received));
    assert_eq!(
        c.advance(&mut peer, &s, &mut accept),
        Ok(Step::Acknowledged)
    );
    s.advance(CONFIG.retries.retention);
    c.advance(&mut peer, &s, &mut accept).unwrap();
    assert!(c.try_ack(&mut peer, &s).unwrap());
    assert_eq!(count, 2);
    assert!(!c.needs_ack());
    assert_eq!(peer.sent.len(), 3);
    assert_eq!(receipt(&peer, 0), Code::OK);
    assert_eq!(peer.sent[0], peer.sent[1]);
    assert_eq!(peer.sent[1], peer.sent[2]);
}
#[test]
fn transient_is_redelivered_and_full_cache_defers() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut buffers = mem.buffers();
    buffers.receipts = &mut buffers.receipts[..1];
    let mut c = Controller::new(CONFIG, buffers).unwrap();
    c.start(&s).unwrap();
    for seq in [22, 22, 23, 22] {
        peer.inject(0, reliable(seq)).unwrap();
    }
    let mut count = 0;
    for _ in 0..4 {
        c.advance(&mut peer, &s, &mut |_| {
            count += 1;
            if count == 1 {
                Code::TRANSIENT
            } else {
                Code::OK
            }
        })
        .unwrap();
        assert!(c.try_ack(&mut peer, &s).unwrap());
    }
    assert_eq!(count, 2);
    assert_eq!(
        (0..4).map(|i| receipt(&peer, i)).collect::<Vec<_>>(),
        [Code::TRANSIENT, Code::OK, Code::TRANSIENT, Code::OK]
    );
    assert!(matches!(peer.request(2).message,Message::Delivery(d) if d.sequence==23));
}
#[test]
fn permission_mismatch_never_reaches_receiver() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    for reliable in [true, false] {
        let message = Message::Nanoapp(Nanoapp {
            message_permissions: 8,
            permissions: 4,
            reliable,
            sequence: 3,
            ..Nanoapp::new(91, 9, 1, b"private")
        });
        peer.inject(CLIENT, message).unwrap();
        let result = c.advance(&mut peer, &s, &mut |_| panic!());
        if reliable {
            assert_eq!(result, Ok(Step::Received));
            assert!(c.try_ack(&mut peer, &s).unwrap());
            assert_eq!(receipt(&peer, 0), Code::PERMISSION_DENIED);
        } else {
            assert_eq!(result, Err(Error::Device(Fault::Permission)));
        }
    }
    assert!(!c.needs_ack());
    assert_eq!(peer.sent.len(), 1);
}
#[test]
fn simultaneous_incoming_delivery_and_retained_request() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.inject(CLIENT, reliable(7)).unwrap();
    let response = s
        .run(c.execute(&mut peer, &s, reliable(11), &mut reject))
        .unwrap();
    assert!(matches!(response,Message::Delivery(d) if d.sequence==11));
    assert_eq!(receipt(&peer, 1), Code::DESTINATION_NOT_FOUND);
    assert_eq!(peer.sent.len(), 2);
}
const LOCAL: EndpointId = EndpointId {
    hub: 2,
    endpoint: 3,
};
const REMOTE: EndpointId = EndpointId {
    hub: 8,
    endpoint: 9,
};
#[test]
fn endpoint_session_and_scoped_delivery() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    let mut session = Session::new(41, LOCAL, REMOTE);
    assert!(session.message(&c, 1, 2, b"data", None).is_err());
    session.begin(&mut c, &s, b"service").unwrap();
    s.run(session.finish(&mut c, &mut peer, &s, &mut reject))
        .unwrap();
    assert_eq!(session.state(), SessionState::Open);
    let msg = session.message(&c, 8, 1, b"rpc", Some(91)).unwrap();
    assert_eq!(c.begin(&s, msg), Ok(Key::Session(41, 91)));
    assert!(
        session
            .try_close(&mut c, &mut peer, &s, Reason::CLOSED)
            .is_err()
    );
    let reply = s.run(c.finish(&mut peer, &s, &mut reject)).unwrap();
    assert!(matches!(reply,Message::SessionDelivery(d) if d.id==41&&d.delivery.sequence==91));
    let inbound = Message::SessionMessage(SessionMessage {
        id: 41,
        kind: 7,
        permissions: 1,
        data: b"test",
        flags: 1,
        sequence: 91,
    });
    peer.inject(CLIENT, inbound).unwrap();
    c.advance(&mut peer, &s, &mut |_| Code::OK).unwrap();
    c.try_ack(&mut peer, &s).unwrap();
    assert!(
        matches!(peer.request(2).message,Message::SessionDelivery(v) if v.id==41&&v.delivery.code==Code::OK)
    );
    assert!(
        session
            .try_close(&mut c, &mut peer, &s, Reason::CLOSED)
            .unwrap()
    );
    assert!(peer.sessions.is_empty());
    assert_eq!(session.state(), SessionState::Closed(Reason::CLOSED));
}
#[test]
fn rejected_and_offered_sessions() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.reject_session = Some(Reason::REJECTED);
    let mut session = Session::new(7, LOCAL, REMOTE);
    session.begin(&mut c, &s, b"test").unwrap();
    assert_eq!(
        s.run(session.finish(&mut c, &mut peer, &s, &mut reject)),
        Err(Error::Device(Fault::Session(3)))
    );
    assert_eq!(session.state(), SessionState::Closed(Reason::REJECTED));
    let binding = c.binding().unwrap();
    let mut incoming = Session::offered(
        binding,
        OpenSession {
            id: 77,
            from: REMOTE,
            to: LOCAL,
            descriptor: b"data",
        },
    );
    assert_eq!(incoming.local(), LOCAL);
    assert_eq!(incoming.remote(), REMOTE);
    peer.cfg.busy = 1;
    assert!(!incoming.try_accept(&mut c, &mut peer, &s).unwrap());
    assert_eq!(incoming.state(), SessionState::Offered);
    assert!(incoming.try_accept(&mut c, &mut peer, &s).unwrap());
    assert!(!incoming.observe(
        binding,
        Message::SessionClosed(SessionClosed {
            id: 22,
            reason: Reason::CRASHED
        })
    ));
    assert!(incoming.observe(
        binding,
        Message::SessionClosed(SessionClosed {
            id: 77,
            reason: Reason::GONE
        })
    ));
    assert_eq!(incoming.state(), SessionState::Closed(Reason::GONE));
    incoming.after_reset();
    assert_eq!(incoming.state(), SessionState::Closed(Reason::RESET));
}
#[test]
fn socket_lifecycle() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    let channel = LeCoc {
        local_cid: 82,
        remote_cid: 80,
        psm: 28,
        local_mtu: 512,
        remote_mtu: 512,
        local_mps: 120,
        remote_mps: 120,
        receive_credits: 5,
        transmit_credits: 5,
    };
    let socket = Socket {
        id: 7,
        name: b"stream",
        acl: 3,
        channel,
        hub: 2,
        endpoint: 12,
    };
    let reply = s
        .run(c.execute(&mut peer, &s, Message::OpenSocket(socket), &mut reject))
        .unwrap();
    assert!(matches!(reply,Message::SocketResult(r) if r.id==7&&r.status==0));
    peer.inject(
        CLIENT,
        Message::CloseSocket(CloseSocket {
            id: 7,
            reason: Some(c"done"),
        }),
    )
    .unwrap();
    let mut id = None;
    c.advance(&mut peer, &s, &mut |notice| {
        if let Notice::Incoming(e) = notice
            && let Message::CloseSocket(req) = e.message
        {
            id = Some(req.id);
        }
        Code::OK
    })
    .unwrap();
    s.run(c.notify(&mut peer, &s, Message::SocketClosed(id.unwrap())))
        .unwrap();
    assert!(peer.sockets.is_empty());
}
#[test]
fn session_future_send() {
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    let mut session = Session::new(8, LOCAL, REMOTE);
    let mut queue = ipc_model::Queue::new(2, 1020);
    let mut ignore = reject;
    {
        let f = session.finish(&mut c, &mut queue, &NopHal, &mut ignore);
        hw::testing::assert_send(&f);
        println!("session {}", size_of_val(&f));
    }
}

#[test]
fn opening_can_withdraw_only_before_publication() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    let mut session = Session::new(7, LOCAL, REMOTE);
    assert!(session.cancel_unsent(&mut c, &s).is_err());
    session.begin(&mut c, &s, b"abc").unwrap();
    peer.cfg.busy = 1;
    assert_eq!(c.advance(&mut peer, &s, &mut reject), Ok(Step::Blocked));
    session.cancel_unsent(&mut c, &s).unwrap();
    assert_eq!(session.state(), SessionState::New);
    assert_eq!(peer.sent.len(), 0);
    session.begin(&mut c, &s, b"def").unwrap();
    assert_eq!(c.advance(&mut peer, &s, &mut reject), Ok(Step::Sent));
    assert!(session.cancel_unsent(&mut c, &s).is_err());
    assert_eq!(session.state(), SessionState::Opening);
    s.run(session.finish(&mut c, &mut peer, &s, &mut reject))
        .unwrap();
    assert_eq!(session.state(), SessionState::Open);
    let Message::OpenSession(offer) = peer.request(0).message else {
        panic!()
    };
    assert_eq!(offer.descriptor, b"def");
    peer.sessions.remove(&7);
    let data = session.message(&c, 3, 0, b"one", Some(8)).unwrap();
    let binding = c.binding().unwrap();
    let answer = s.run(c.execute(&mut peer, &s, data, &mut reject)).unwrap();
    assert!(session.observe(binding, answer));
    assert_eq!(session.state(), SessionState::Closed(Reason::INVALID));
    assert!(session.message(&c, 3, 0, b"two", Some(9)).is_err());
    assert_eq!(peer.sent.len(), 2);
}

#[test]
fn reopening_identical_sessions_cannot_reuse_retired_offers_or_openings() {
    let s = sim();
    let mut p = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    let old = c.binding().unwrap();
    let mut offer = Session::offered(
        old,
        OpenSession {
            id: 3,
            from: REMOTE,
            to: LOCAL,
            descriptor: b"remote",
        },
    );
    let mut prior = Session::new(7, LOCAL, REMOTE);
    prior.begin(&mut c, &s, b"open").unwrap();
    s.run(prior.finish(&mut c, &mut p, &s, &mut reject))
        .unwrap();
    let mut interrupted = Session::new(8, LOCAL, REMOTE);
    interrupted.begin(&mut c, &s, b"pending").unwrap();
    c.lost(&s);
    assert_eq!(c.pending(), Some(Key::Open(8)));
    assert_eq!(c.binding(), None);
    assert!(!prior.current(&c));
    assert!(prior.message(&c, 1, 0, b"stop", None).is_err());
    c.after_reset(&s);
    c.start(&s).unwrap();
    assert_eq!(c.pending(), None);
    let fresh = c.binding().unwrap();
    assert_ne!(old, fresh);
    p = Model::default();
    assert!(offer.try_accept(&mut c, &mut p, &s).is_err());
    assert!(prior.try_close(&mut c, &mut p, &s, Reason::CLOSED).is_err());
    assert!(!prior.observe(
        fresh,
        Message::SessionClosed(SessionClosed {
            id: 7,
            reason: Reason::GONE
        })
    ));
    let mut new = Session::new(8, LOCAL, REMOTE);
    new.begin(&mut c, &s, b"pending").unwrap();
    assert!(!new.observe(old, Message::SessionOpened(8)));
    assert!(interrupted.cancel_unsent(&mut c, &s).is_err());
    assert!(
        s.run(interrupted.finish(&mut c, &mut p, &s, &mut reject))
            .is_err()
    );
    assert_eq!(p.sent.len(), 0);
    s.run(new.finish(&mut c, &mut p, &s, &mut reject)).unwrap();
    assert!(new.current(&c));
    new.message(&c, 2, 0, b"rpc", None).unwrap();
    assert!(new.try_close(&mut c, &mut p, &s, Reason::CLOSED).unwrap());
    assert_eq!(p.sent.len(), 2);
}
#[test]
fn incoming_duplicate_cache_and_queued_status_end_with_the_hub() {
    let s = sim();
    let mut p = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    s.run(c.execute(&mut p, &s, Message::QueryHub, &mut reject))
        .unwrap();
    assert!(c.capabilities().is_some());
    p.inject(0, reliable(44)).unwrap();
    assert_eq!(c.advance(&mut p, &s, &mut reject), Ok(Step::Received));
    assert!(c.needs_ack());
    let mut replacement = ipc_model::Boot::new(Model::default(), 0);
    assert_eq!(c.try_ack(&mut replacement, &s), Err(chre::Error::Gone));
    assert_eq!(replacement.port.sent.len(), 0);
    assert!(!c.needs_ack());
    assert!(c.capabilities().is_none());
    assert!(c.start(&s).is_err());
    c.after_reset(&s);
    p = Model::default();
    c.start(&s).unwrap();
    p.inject(0, reliable(44)).unwrap();
    let mut count = 0;
    assert_eq!(
        c.advance(&mut p, &s, &mut |_| {
            count += 1;
            Code::OK
        }),
        Ok(Step::Received)
    );
    assert_eq!(count, 1);
    assert!(c.try_ack(&mut p, &s).unwrap());
    assert_eq!(receipt(&p, 0), Code::OK);
    let old = c.binding();
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    assert_ne!(c.binding(), old);
}
