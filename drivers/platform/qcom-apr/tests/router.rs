//! Selector isolation, delivery order, backpressure and revocation.
mod common;
use apr::{Address, Header, domain, service};
use common::{
    AUDIO_PORT as A, VOICE_PORT as V, audio, fast, host, original, packet, response, voice, world,
};
use hw::{Kind, time::ms};
use ipc::Packet;
use proptest::prelude::*;
use qcom_apr::{Controller, Endpoint, Error, Invalid, Remote, Route, Slot, State, Step};
use qcom_apr_model::{Fault, Model, ModelConfig};

#[test]
fn overlapping_or_impossible_routes_are_rejected() {
    let any = [Route::service(service::ASM)];
    let session = [Route {
        service: service::ASM,
        mask: 0xff00,
        value: 0x400,
    }];
    let mut endpoints = [
        Endpoint::new(&any, &mut []),
        Endpoint::new(&session, &mut []),
    ];
    assert!(matches!(
        Controller::new(Remote::Audio, &mut endpoints, &mut [0; 64]),
        Err(Error::Invalid(Invalid::Binding))
    ));
    let wrong = [Route {
        service: service::ASM,
        mask: 0xff00,
        value: 0x401,
    }];
    let mut endpoints = [Endpoint::new(&wrong, &mut [])];
    assert!(Controller::new(Remote::Audio, &mut endpoints, &mut [0; 64]).is_err());
    let mut short = [0; 19];
    let mut slots = [Slot::new(&mut short)];
    let mut endpoints = [Endpoint::new(&any, &mut slots)];
    assert!(Controller::new(Remote::Audio, &mut endpoints, &mut [0; 64]).is_err());
    let mut endpoints = [Endpoint::new(&any, &mut [])];
    assert!(Controller::new(Remote::Audio, &mut endpoints, &mut [0; 19]).is_err());
}

#[test]
fn masked_session_ports_retain_all_sixteen_bits() {
    let s = host();
    let mut link = Model::default();
    let low = [Route {
        service: service::ASM,
        mask: 0xff00,
        value: 0x100,
    }];
    let high = [Route::port(service::ASM, 0x8102)];
    let voice = qcom_apr::voice(2);
    let mut endpoints = [
        Endpoint::new(&low, &mut []),
        Endpoint::new(&high, &mut []),
        Endpoint::new(&voice, &mut []),
    ];
    let mut scratch = [0; 96];
    let mut c = Controller::new(Remote::Audio, &mut endpoints, &mut scratch).unwrap();
    c.start(&s).unwrap();
    let mut high_request = audio(3);
    high_request.source.port = 0x8102;
    let body = original(high_request);
    assert!(c.port(&s, &mut link, 0).unwrap().try_send(&body).is_err());
    assert!(c.port(&s, &mut link, 1).unwrap().try_send(&body).unwrap());
    assert_eq!(c.pump(&s, &mut link).unwrap(), Step::Blocked(1));
    assert_eq!(c.peek(1).unwrap().unwrap().0.destination.port, 0x8102);
    assert_eq!(c.receive(0, &mut [0; 48]).unwrap(), None);
    assert_eq!(c.receive(1, &mut [0; 48]).unwrap(), Some(28));
    for service in [service::MVM, service::CVS, service::CVP] {
        assert_eq!(c.route(Address::new(domain::APPS, service, 2)), Some(2));
        assert_eq!(c.route(Address::new(domain::APPS, service, 3)), None);
    }
    c.stop(&s).unwrap();
}

#[test]
fn queue_full_retains_packet_after_older_data_and_blocks_further_reads() {
    world(|c| {
        let s = host();
        let mut link = Model::default();
        c.start(&s).unwrap();
        let mut buf = [0; 128];
        for id in 1..=2 {
            assert!(link.post(&response(voice(id))));
        }
        assert!(link.post(&response(audio(3))));
        assert_eq!(c.pump(&s, &mut link), Ok(Step::Queued(V)));
        assert_eq!(c.pump(&s, &mut link), Ok(Step::Blocked(V)));
        assert_eq!(c.blocked(), Some(V));
        assert!(c.stop(&s).is_err());
        assert_eq!(
            c.port(&s, &mut link, A).unwrap().try_recv(&mut buf),
            Ok(None)
        );
        assert_eq!(link.accesses(), 2);
        assert_eq!(c.endpoint(V).unwrap().pending(), 1);
        assert_eq!(c.peek(V).unwrap().unwrap().0.token, 1);
        assert_eq!(
            c.receive(V, &mut [0; 27]),
            Err(Error::Invalid(Invalid::Storage))
        );
        assert_eq!(c.receive(V, &mut buf), Ok(Some(28)));
        assert_eq!(buf[..28], response(voice(1)));
        assert_eq!(c.peek(V).unwrap().unwrap().0.token, 2);
        assert_eq!(c.pump(&s, &mut link), Ok(Step::Queued(V)));
        assert_eq!(link.accesses(), 2);
        assert_eq!(c.receive(V, &mut buf), Ok(Some(28)));
        assert_eq!(buf[..28], response(voice(2)));
        assert_eq!(
            c.port(&s, &mut link, A).unwrap().try_recv(&mut buf),
            Ok(Some(28))
        );
        assert_eq!(buf[..28], response(audio(3)));
        c.stop(&s).unwrap();
    });
}

#[test]
fn direct_oversize_delivery_keeps_the_packet_across_short_buffer_retries() {
    world(|c| {
        let s = host();
        let mut p = Model::default();
        c.start(&s).unwrap();
        assert!(p.event(voice(0), 33, &[3; 120]));
        assert_eq!(c.pump(&s, &mut p), Ok(Step::Blocked(V)));
        assert_eq!(c.peek(V).unwrap().unwrap().1, 140);
        assert_eq!(
            c.receive(V, &mut [0; 80]),
            Err(Error::Invalid(Invalid::Storage))
        );
        assert_eq!(c.blocked(), Some(V));
        let mut bytes = [0; 160];
        assert_eq!(
            c.port(&s, &mut p, V).unwrap().try_recv(&mut bytes),
            Ok(Some(140))
        );
        assert_eq!(bytes[20..140], [3; 120]);
        assert_eq!(c.blocked(), None);
        assert_eq!(p.accesses(), 1);
    });
}

#[test]
fn no_cross_port_send_and_no_access_before_online() {
    world(|c| {
        let s = host();
        let mut link = Model::default();
        assert!(c.port(&s, &mut link, A).is_err());
        assert!(c.pump(&s, &mut link).is_err());
        c.start(&s).unwrap();
        assert!(c.start(&s).is_err());
        assert!(c.port(&s, &mut link, 2).is_err());
        let mut header = audio(4);
        let mut client = c.port(&s, &mut link, V).unwrap();
        assert_eq!(
            client.try_send(&original(header)),
            Err(Error::Invalid(Invalid::Route))
        );
        header.source.service = service::CVS;
        assert!(client.try_send(&original(header)).is_err());
        header.destination.service = service::CVS;
        header.destination.domain = domain::MODEM;
        assert!(client.try_send(&original(header)).is_err());
        assert!(client.try_send(&[0; 5]).is_err());
        assert_eq!(link.accesses(), 0);
        c.stop(&s).unwrap();
        assert!(c.port(&s, &mut link, A).is_err());
    });
}

#[test]
fn unbound_foreign_and_malformed_messages_do_not_replace_valid_events() {
    world(|c| {
        let s = host();
        let mut p = Model::default();
        c.start(&s).unwrap();
        let mut bad = audio(7);
        bad.destination.domain = domain::MODEM;
        let unknown = Header::adsp(service::USM, 1, 1, 2, 44);
        assert!(p.post(&response(unknown)));
        assert!(p.post(&response(bad)));
        assert!(p.post(&[1, 2, 3]));
        assert!(p.post(&response(audio(9))));
        assert!(matches!(c.pump(&s, &mut p), Ok(Step::Unbound(_))));
        assert!(matches!(c.pump(&s, &mut p), Ok(Step::Foreign(_))));
        assert!(matches!(c.pump(&s, &mut p), Ok(Step::Malformed(_))));
        assert_eq!(c.pump(&s, &mut p), Ok(Step::Queued(A)));
        assert_eq!(c.peek(A).unwrap().unwrap().0.token, 9);
    });
}

#[test]
fn oversized_transport_packet_is_not_truncated_by_router() {
    world(|c| {
        let s = host();
        let mut p = Model::default();
        c.start(&s).unwrap();
        assert!(p.event(audio(2), 42, &[4; 257]));
        assert_eq!(c.pump(&s, &mut p), Err(Error::Invalid(Invalid::Storage)));
        let mut dst = [0; 300];
        assert_eq!(p.try_recv(&mut dst), Ok(Some(277)));
        assert_eq!(c.state(), State::Online);
    });
}

#[test]
fn transport_reset_revokes_all_queued_replies() {
    world(|c| {
        let s = host();
        let mut p = Model::default();
        c.start(&s).unwrap();
        assert!(p.post(&response(voice(1))));
        assert!(p.event(audio(2), apr::RESET_EVENTS, &[]));
        assert_eq!(c.pump(&s, &mut p), Ok(Step::Queued(V)));
        assert_eq!(
            c.port(&s, &mut p, A).unwrap().try_recv(&mut [0; 64]),
            Err(Error::Gone)
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.peek(V), Ok(None));
        assert_eq!(c.receive(V, &mut [0; 64]), Err(Error::Gone));
        assert!(matches!(c.port(&s, &mut p, A), Err(Error::Gone)));
        let mut replacement = Model::default();
        c.start(&s).unwrap();
        assert_eq!(c.pump(&s, &mut replacement), Ok(Step::Idle));
        c.stop(&s).unwrap();
    });
}

#[test]
fn modem_routes_and_commands_use_a_distinct_remote_domain() {
    let s = host();
    let mut link = Model::default();
    let routes = [Route::service(apr::modem::CVS)];
    let mut eps = [Endpoint::new(&routes, &mut [])];
    let mut scratch = [0; 64];
    let mut c = Controller::new(Remote::Modem, &mut eps, &mut scratch).unwrap();
    c.start(&s).unwrap();
    let mut h = Header::adsp(apr::modem::CVS, 3, 0, 7, 9);
    let mut port = c.port(&s, &mut link, 0).unwrap();
    assert!(port.try_send(&original(h)).is_err());
    h.destination.domain = domain::MODEM;
    assert!(port.try_send(&original(h)).unwrap());
    let mut out = [0; 32];
    assert_eq!(port.try_recv(&mut out), Ok(Some(28)));
    assert_eq!(
        apr::Packet::parse(&out[..28]).unwrap().reply_to(h),
        Ok(Some(apr::Reply::Result(0)))
    );
}

#[test]
fn bounded_empty_wait_and_nonblocking_send_backpressure() {
    world(|c| {
        let s = host();
        let mut p = Model::new(ModelConfig {
            depth: 1,
            automatic: false,
            ..Default::default()
        });
        c.start(&s).unwrap();
        let wait = s.run_within(ms(10), c.wait(&s, &mut p, fast())).unwrap();
        assert!(matches!(wait, Err(Error::Timeout { .. })));
        let mut port = c.port(&s, &mut p, A).unwrap();
        assert_eq!(port.try_send(&original(audio(1))), Ok(true));
        assert_eq!(port.try_send(&original(audio(2))), Ok(false));
        assert_eq!(p.take().unwrap(), original(audio(1)));
        p.inject(Fault::Transport(Kind::Gone));
        assert_eq!(
            c.port(&s, &mut p, A).unwrap().try_send(&original(audio(2))),
            Err(Error::Gone)
        );
        assert_eq!(c.state(), State::Failed);
    });
}

#[test]
fn source_service_can_differ_for_a_remote_notification() {
    world(|c| {
        let s = host();
        let mut p = Model::default();
        c.start(&s).unwrap();
        let mut event = voice(5).response(81);
        event.kind = apr::Kind::Event;
        event.source.service = service::MVM;
        assert!(p.post(&packet(event, &[3])));
        assert_eq!(s.run(c.wait(&s, &mut p, fast())), Ok(Step::Queued(V)));
        assert_eq!(c.peek(V).unwrap().unwrap().0, event);
    });
}

proptest! {
    #[test]
    fn variable_length_queued_packets_preserve_exact_bytes(tokens in prop::collection::vec((any::<u32>(),0usize..=210),1..=14)){
        world(|c|{
            let s=host();
            let mut p=Model::default();
            c.start(&s).unwrap();
            let mut out=[0;256];
            for &(token,n) in &tokens{
                let bytes=packet(audio(token).response(18),&vec![token as u8;n]);
                assert!(p.post(&bytes));
                let got=c.pump(&s,&mut p).unwrap();
                assert_eq!(got,if bytes.len()<=64{Step::Queued(A)}else{Step::Blocked(A)});
                let len=c.receive(A,&mut out).unwrap().unwrap();
                assert_eq!(bytes,out[..len]);
            }
            c.stop(&s).unwrap();
        });
    }
}

#[test]
fn transport_replacement_discards_stale_replies_on_all_routes() {
    use ipc_model::Boot;
    for other in [Some(9), None] {
        world(|c| {
            let s = host();
            c.start(&s).unwrap();
            let mut p = Boot::new(Model::default(), 8);
            assert_eq!(c.port(&s, &mut p, A).unwrap().generation(), Some(8));
            for header in [voice(11), audio(12), voice(13)] {
                assert!(p.port.post(&response(header)));
                c.pump(&s, &mut p).unwrap();
            }
            assert_eq!(c.endpoint(A).unwrap().pending(), 1);
            assert_eq!(c.endpoint(V).unwrap().pending(), 1);
            p.generation = other;
            if other.is_none() {
                assert!(matches!(c.port(&s, &mut p, V), Err(Error::Gone)));
            } else {
                assert_eq!(c.pump(&s, &mut p), Err(Error::Gone));
            }
            assert_eq!(c.state(), State::Failed);
            assert_eq!(c.endpoint(A).unwrap().pending(), 0);
            assert_eq!(c.endpoint(V).unwrap().pending(), 0);
            assert_eq!(c.receive(V, &mut [0; 128]), Err(Error::Gone));
            c.start(&s).unwrap();
            assert_eq!(c.port(&s, &mut p, A).unwrap().generation(), other);
            assert_eq!(c.receive(V, &mut [0; 128]), Ok(None));
        });
    }
}
