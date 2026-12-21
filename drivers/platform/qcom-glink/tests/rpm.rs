//! RPM all-word message RAM, aligned frame padding and missing credits.
mod common;
use common::{channel, fast, world};
use ipc::Packet;
use qcom_glink::{Controller, Error, Event, Fault, Invalid, Signals, Slot, wire::Command};
use qcom_glink_model::Message;

#[test]
fn word_only_frames_and_odd_final_bytes() {
    let w = world();
    let mut ram = w.rpm(160);
    let mut buffer = [0; 72];
    let mut slots = [Slot::new(&mut buffer)];
    let mut channels = [channel(b"echo", &mut slots)];
    let mut c = Controller::new(w.bell(), fast(), &mut channels).unwrap();
    c.start_rpm(&w.s, &mut ram).unwrap();
    w.s.run(c.connect(&w.s, &mut ram, 0)).unwrap();
    assert_eq!(c.features(), 0);
    for len in 1..=64 {
        let bytes = vec![0xff; len];
        let mut result = [0; 72];
        let mut port = c.port(&w.s, &mut ram, 0).unwrap();
        assert_eq!(port.try_send(&bytes), Ok(true));
        assert_eq!(port.try_recv(&mut result), Ok(Some(len)));
        assert_eq!(bytes, &result[..len]);
    }
    w.s.with_device(|m, _| {
        assert!(m.peer.log.iter().all(|v| !matches!(
            v.command,
            Command::Intent | Command::RxDone | Command::RxDoneReuse
        )));
    });
    w.s.run(c.close(&w.s, &mut ram, 0)).unwrap();
    c.stop(&w.s).unwrap();
}
#[test]
fn undrained_message_holds_remote_tail() {
    let w = world();
    let mut ram = w.rpm(240);
    let mut buffer = [0; 40];
    let mut slots = [Slot::new(&mut buffer)];
    let mut channels = [channel(b"echo", &mut slots)];
    let mut c = Controller::new(w.bell(), fast(), &mut channels).unwrap();
    c.start_rpm(&w.s, &mut ram).unwrap();
    w.s.run(c.connect(&w.s, &mut ram, 0)).unwrap();
    w.post(&Message::data(49, 0, true, b"one", 0));
    w.post(&Message::data(49, 0, true, b"two", 0));
    assert_eq!(c.pump(&w.s, &mut ram), Ok(Event::Message(0)));
    assert_eq!(c.pump(&w.s, &mut ram), Ok(Event::Blocked));
    let mut dst = [0; 3];
    let mut p = c.port(&w.s, &mut ram, 0).unwrap();
    assert_eq!(p.try_recv(&mut dst), Ok(Some(3)));
    assert_eq!(&dst, b"one");
    assert_eq!(p.try_recv(&mut dst), Ok(Some(3)));
    assert_eq!(&dst, b"two");
    assert_eq!(p.try_send(&[1; 65]), Err(Error::Invalid(Invalid::Length)));
}
#[test]
fn bad_toc_geometry_rejected_before_cursor_reset() {
    for (offset, val) in [
        (0, 0),
        (4, 21),
        (8, 0),
        (12, 3),
        (16, 257),
        (24, 0),
        (28, 0xffff_fff8),
    ] {
        let w = world();
        let mut ram = w.rpm(256);
        let mut buffer = [0; 16];
        let mut slots = [Slot::new(&mut buffer)];
        let mut channels = [channel(b"t", &mut slots)];
        let mut c = Controller::new(w.bell(), fast(), &mut channels).unwrap();
        w.s.with_device(|m, _| {
            let i = m.rpm.len() - 256 + offset;
            m.rpm[i..i + 4].copy_from_slice(&u32::to_le_bytes(val));
            m.rpm[4] = 8;
        });
        assert_eq!(
            c.start_rpm(&w.s, &mut ram),
            Err(Error::Device(Fault::Geometry))
        );
        assert_eq!(w.s.with_device(|m, _| m.rpm[4]), 8);
    }
}
#[test]
fn notifications_and_unexpected_intents() {
    let w = world();
    let mut ram = w.rpm(256);
    let mut buffer = [0; 32];
    let mut slots = [Slot::new(&mut buffer)];
    let mut channels = [channel(b"t", &mut slots)];
    let mut c = Controller::new(w.bell(), fast(), &mut channels).unwrap();
    c.start_rpm(&w.s, &mut ram).unwrap();
    w.s.run(c.connect(&w.s, &mut ram, 0)).unwrap();
    assert!(c.signals(&w.s, &mut ram, 0, Signals(55)).unwrap());
    assert_eq!(c.pump(&w.s, &mut ram), Ok(Event::Signals(0, Signals(55))));
    let before = w.s.with_device(|m, _| m.ipcc.sent.len());
    w.post(&Message::control(Command::ReadNotify, 0, 0));
    c.pump(&w.s, &mut ram).unwrap();
    assert_eq!(w.s.with_device(|m, _| m.ipcc.sent.len()), before + 1);
    w.post(&Message::intents(49, &[(34, 7)]));
    assert_eq!(
        c.pump(&w.s, &mut ram),
        Err(Error::Unsupported(qcom_glink::Unsupported::Mode))
    );
}
