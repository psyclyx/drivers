//! Selector isolation, delivery order, backpressure and revocation.
mod common;
use Route::{Port, Range, Rest};
use common::{
    AUDIO_PORT as A, USER_PORT as U, audio, fast, host, original, packet, response, user, world,
};
use gpr::{Header, domain};
use hw::{Kind, time::ms};
use ipc::Packet;
use proptest::prelude::*;
use qcom_gpr::{Controller, Endpoint, Error, Invalid, Remote, Route, Slot, State, Step};
use qcom_gpr_model::{Fault, Model, ModelConfig};

#[test]
fn ambiguous_routes_and_short_storage_are_rejected() {
    let build = |a: &[Route], b: &[Route]| {
        let mut endpoints = [Endpoint::new(a, &mut []), Endpoint::new(b, &mut [])];
        Controller::new(Remote::Audio, &mut endpoints, &mut [0; 64])
            .map(|_| ())
            .map_err(|e| assert_eq!(e, Error::Invalid(Invalid::Binding)))
    };
    assert_eq!(build(&[Port(3)], &[Range(1, 3)]), Err(()));
    assert_eq!(build(&[Range(5, 9)], &[Range(9, 12)]), Err(()));
    assert_eq!(build(&[Rest], &[Port(1), Rest]), Err(()));
    assert_eq!(build(&[Range(4, 3)], &[Rest]), Err(()));
    assert_eq!(build(&[], &[Rest]), Err(()));
    assert_eq!(
        build(&[Range(5, 8)], &[Range(9, u32::MAX), Port(3)]),
        Ok(())
    );
    let mut short = [0; 23];
    let mut slots = [Slot::new(&mut short)];
    let mut endpoints = [Endpoint::new(&[Rest], &mut slots)];
    assert!(Controller::new(Remote::Audio, &mut endpoints, &mut [0; 64]).is_err());
    let mut endpoints = [Endpoint::new(&[Rest], &mut [])];
    assert!(Controller::new(Remote::Audio, &mut endpoints, &mut [0; 23]).is_err());
}

#[test]
fn explicit_ports_win_over_the_remaining_ones() {
    let s = host();
    let mut link = Model::default();
    // The order of the endpoints does not matter.
    let mut endpoints = [
        Endpoint::new(&qcom_gpr::USER, &mut []),
        Endpoint::new(&[Route::Range(0x1000_0000, 0x1000_00ff)], &mut []),
        Endpoint::new(&qcom_gpr::AUDIO, &mut []),
    ];
    let mut scratch = [0; 96];
    let mut c = Controller::new(Remote::Audio, &mut endpoints, &mut scratch).unwrap();
    for (port, index) in [
        (3, 2),
        (7, 2),
        (0x1000_00ff, 1),
        (0x1000_0100, 0),
        (0x17, 0),
        (0, 0),
        (u32::MAX, 0),
    ] {
        assert_eq!(c.route(port), Some(index));
    }
    c.start(&s).unwrap();
    // The user endpoint cannot speak for a kernel port.
    let body = original(audio(3));
    assert!(c.port(&s, &mut link, 0).unwrap().try_send(&body).is_err());
    assert!(c.port(&s, &mut link, 2).unwrap().try_send(&body).unwrap());
    assert_eq!(c.pump(&s, &mut link).unwrap(), Step::Blocked(2));
    assert_eq!(c.receive(0, &mut [0; 48]).unwrap(), None);
    assert_eq!(c.receive(2, &mut [0; 48]).unwrap(), Some(32));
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
            assert!(link.post(&response(user(id))));
        }
        assert!(link.post(&response(audio(3))));
        assert_eq!(c.pump(&s, &mut link), Ok(Step::Queued(U)));
        assert_eq!(c.pump(&s, &mut link), Ok(Step::Blocked(U)));
        assert_eq!(c.blocked(), Some(U));
        assert!(c.stop(&s).is_err());
        assert_eq!(
            c.port(&s, &mut link, A).unwrap().try_recv(&mut buf),
            Ok(None)
        );
        assert_eq!(link.accesses(), 2);
        assert_eq!(c.endpoint(U).unwrap().pending(), 1);
        assert_eq!(c.peek(U).unwrap().unwrap().0.token, 1);
        assert_eq!(
            c.receive(U, &mut [0; 31]),
            Err(Error::Invalid(Invalid::Storage))
        );
        assert_eq!(c.receive(U, &mut buf), Ok(Some(32)));
        assert_eq!(buf[..32], response(user(1)));
        assert_eq!(c.peek(U).unwrap().unwrap().0.token, 2);
        assert_eq!(c.pump(&s, &mut link), Ok(Step::Queued(U)));
        assert_eq!(link.accesses(), 2);
        assert_eq!(c.receive(U, &mut buf), Ok(Some(32)));
        assert_eq!(buf[..32], response(user(2)));
        assert_eq!(
            c.port(&s, &mut link, A).unwrap().try_recv(&mut buf),
            Ok(Some(32))
        );
        assert_eq!(buf[..32], response(audio(3)));
        c.stop(&s).unwrap();
    });
}

#[test]
fn direct_oversize_delivery_keeps_the_packet_across_short_buffer_retries() {
    world(|c| {
        let s = host();
        let mut p = Model::default();
        c.start(&s).unwrap();
        assert!(p.event(user(0), 0x0300_1000, &[3; 120]));
        assert_eq!(c.pump(&s, &mut p), Ok(Step::Blocked(U)));
        assert_eq!(c.peek(U).unwrap().unwrap().1, 144);
        assert_eq!(
            c.receive(U, &mut [0; 80]),
            Err(Error::Invalid(Invalid::Storage))
        );
        assert_eq!(c.blocked(), Some(U));
        let mut bytes = [0; 160];
        assert_eq!(
            c.port(&s, &mut p, U).unwrap().try_recv(&mut bytes),
            Ok(Some(144))
        );
        assert_eq!(bytes[24..144], [3; 120]);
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
        let mut client = c.port(&s, &mut link, U).unwrap();
        assert_eq!(
            client.try_send(&original(header)),
            Err(Error::Invalid(Invalid::Route))
        );
        header.source.port = 0x2002;
        header.source.domain = domain::MODEM;
        assert!(client.try_send(&original(header)).is_err());
        header.source.domain = domain::APPS;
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
    let s = host();
    let mut p = Model::default();
    let mut endpoints = [Endpoint::new(&qcom_gpr::AUDIO, &mut [])];
    let mut scratch = [0; 96];
    let mut c = Controller::new(Remote::Audio, &mut endpoints, &mut scratch).unwrap();
    c.start(&s).unwrap();
    let mut bad = audio(7);
    bad.destination.domain = domain::MODEM;
    assert!(p.post(&response(user(2))));
    assert!(p.post(&response(bad)));
    assert!(p.post(&[1, 2, 3]));
    assert!(p.post(&response(audio(9))));
    assert!(matches!(c.pump(&s, &mut p), Ok(Step::Unbound(_))));
    assert!(matches!(c.pump(&s, &mut p), Ok(Step::Foreign(_))));
    assert!(matches!(c.pump(&s, &mut p), Ok(Step::Malformed(_))));
    assert_eq!(c.pump(&s, &mut p), Ok(Step::Blocked(0)));
    assert_eq!(c.peek(0).unwrap().unwrap().0.token, 9);
}

#[test]
fn oversized_transport_packet_is_not_truncated_by_router() {
    world(|c| {
        let s = host();
        let mut p = Model::default();
        c.start(&s).unwrap();
        assert!(p.event(audio(2), 0x0300_1000, &[4; 257]));
        assert_eq!(c.pump(&s, &mut p), Err(Error::Invalid(Invalid::Storage)));
        let mut dst = [0; 300];
        assert_eq!(p.try_recv(&mut dst), Ok(Some(281)));
        assert_eq!(c.state(), State::Online);
    });
}

#[test]
fn modem_uses_a_distinct_remote_domain() {
    let s = host();
    let mut link = Model::default();
    let mut eps = [Endpoint::new(&[Route::Port(3)], &mut [])];
    let mut scratch = [0; 64];
    let mut c = Controller::new(Remote::Modem, &mut eps, &mut scratch).unwrap();
    c.start(&s).unwrap();
    let mut h = Header::adsp(3, 4, 7, 0x0100_1002);
    let mut port = c.port(&s, &mut link, 0).unwrap();
    assert!(port.try_send(&original(h)).is_err());
    h.destination.domain = domain::MODEM;
    assert!(port.try_send(&original(h)).unwrap());
    let mut out = [0; 32];
    assert_eq!(port.try_recv(&mut out), Ok(Some(32)));
    assert_eq!(
        gpr::Packet::parse(&out).unwrap().reply_to(h),
        Ok(Some(gpr::Reply::Result(0)))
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
fn an_event_from_any_module_reaches_the_port() {
    world(|c| {
        let s = host();
        let mut p = Model::default();
        c.start(&s).unwrap();
        let mut event = user(5).response(0x0300_1000);
        event.source.port = 0x6002;
        assert!(p.post(&packet(event, &[3])));
        assert_eq!(s.run(c.wait(&s, &mut p, fast())), Ok(Step::Queued(U)));
        assert_eq!(c.peek(U).unwrap().unwrap().0, event);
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
                let bytes=packet(audio(token).response(0x0200_1003),&vec![token as u8;n]);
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
            for header in [user(11), audio(12), user(13)] {
                assert!(p.port.post(&response(header)));
                c.pump(&s, &mut p).unwrap();
            }
            assert_eq!(c.endpoint(A).unwrap().pending(), 1);
            assert_eq!(c.endpoint(U).unwrap().pending(), 1);
            p.generation = other;
            if other.is_none() {
                assert!(matches!(c.port(&s, &mut p, U), Err(Error::Gone)));
            } else {
                assert_eq!(c.pump(&s, &mut p), Err(Error::Gone));
            }
            assert_eq!(c.state(), State::Failed);
            assert_eq!(c.endpoint(A).unwrap().pending(), 0);
            assert_eq!(c.endpoint(U).unwrap().pending(), 0);
            assert_eq!(c.receive(U, &mut [0; 128]), Err(Error::Gone));
            c.start(&s).unwrap();
            assert_eq!(c.port(&s, &mut p, A).unwrap().generation(), other);
            assert_eq!(c.receive(U, &mut [0; 128]), Ok(None));
        });
    }
}
