//! Full duplex HCI over partial serial FIFOs and independent sleep votes.
mod common;
use bt_hci::{Control, Data, Demux, Event, Inbound, Link, PacketType, Transport, XportError};
use common::*;
use hci_uart::{
    Error, Fault, Invalid, NoWake, State, Wait, command_only,
    ibs::{Action, Ibs, Tx},
    wire::Signal,
};
use hci_uart_model::{Fault as Inject, Profile};
use hw::{
    BusAddr, Segment,
    time::{ms, us},
};

const ACL: Segment = Segment::new(BusAddr(0x4000), 9);
const FRAME: [u8; 9] = [1, 0, 5, 0, 1, 0xfc, 0xfe, 0xfd, 5];
const RESET: [u8; 3] = [3, 0x0c, 0];
fn mapped(segment: Segment, dst: &mut [u8]) -> bool {
    if segment != ACL {
        return false;
    }
    dst.copy_from_slice(&FRAME);
    true
}

#[test]
fn command_never_interleaves_a_partial_data_frame() {
    let (s, mut u) = world(Profile::Plain, 2);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.start(&mut u, &s)).unwrap();
    {
        let mut port = c.port(&mut u, &s, mapped, NoWake);
        assert_eq!(port.recv(&s), Err(XportError::NotOpen));
        s.run(port.open(&s)).unwrap();
        port.send_data(&s, PacketType::Acl, ACL, 42).unwrap();
        assert_eq!(port.take_sent(), None);
        s.run(port.send_command(&s, &RESET)).unwrap();
        assert_eq!(s.run(port.send_command(&s, &RESET)), Err(XportError::Busy));
        assert_eq!(
            port.send_data(&s, PacketType::Acl, ACL, 3),
            Err(XportError::Busy)
        );
        assert!(port.deadline().is_some());
        let mut reply = false;
        for _ in 0..16 {
            if let Some(p) = port.recv(&s).unwrap() {
                assert_eq!(p.kind, PacketType::Event);
                assert!(matches!(
                    Event::parse(p.bytes),
                    Ok(Event::CmdComplete { .. })
                ));
                reply = true;
            }
        }
        assert!(reply);
        assert_eq!(
            port.send_data(&s, PacketType::Acl, ACL, 3),
            Err(XportError::Busy)
        );
        assert_eq!(port.take_sent(), Some((42, Ok(()))));
        assert_eq!(port.take_sent(), None);
        assert_eq!(port.deadline(), None);
        s.run(port.close(&s)).unwrap();
    }
    assert_eq!(c.state(), State::Ready);
    assert_eq!(u.serial.peer.errors, 0);
    assert_eq!(u.serial.peer.data, [(PacketType::Acl, FRAME.to_vec())]);
    assert_eq!(u.serial.peer.commands, [RESET.to_vec()]);
}
#[test]
fn three_packet_kinds_and_malformed_payload() {
    let (s, mut u) = world(Profile::Plain, 16);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.start(&mut u, &s)).unwrap();
    {
        let mut port = c.port(&mut u, &s, command_only, NoWake);
        s.run(port.open(&s)).unwrap();
        assert_eq!(
            s.run(port.send_command(&s, &[3, 0x0c, 1])),
            Err(XportError::Corrupt)
        );
        assert_eq!(
            port.send_data(&s, PacketType::Acl, ACL, 4),
            Err(XportError::Io)
        );
        assert_eq!(
            port.send_data(&s, PacketType::Event, ACL, 4),
            Err(XportError::NoEndpoint)
        );
        let bad = Segment::new(BusAddr(u64::MAX - 4), 8);
        assert_eq!(
            port.send_data(&s, PacketType::Acl, bad, 4),
            Err(XportError::Corrupt)
        );
    }
    for (kind, bytes) in [
        (PacketType::Sco, &[2, 0, 2, 1, 2][..]),
        (PacketType::Iso, &[2, 0, 2, 0x40, 3, 4]),
        (PacketType::Acl, &FRAME),
    ] {
        let read = |_: Segment, dst: &mut [u8]| {
            dst.copy_from_slice(bytes);
            true
        };
        let mut port = c.port(&mut u, &s, read, NoWake);
        let seg = Segment::new(BusAddr(9), bytes.len() as u32);
        port.send_data(&s, kind, seg, 7).unwrap();
        assert_eq!(port.take_sent(), Some((7, Ok(()))));
    }
    assert_eq!(u.serial.peer.data.len(), 3);
    let mut bad = c.port(
        &mut u,
        &s,
        |_, dst| {
            dst.fill(0);
            true
        },
        NoWake,
    );
    assert_eq!(
        bad.send_data(&s, PacketType::Acl, ACL, 4),
        Err(XportError::Corrupt)
    );
}

#[test]
fn accepted_payload_has_one_return_on_loss_or_reset() {
    for reset in [true, false] {
        let (s, mut u) = world(Profile::Plain, 1);
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        {
            s.run(c.start(&mut u, &s)).unwrap();
            let mut port = c.port(&mut u, &s, mapped, NoWake);
            s.run(port.open(&s)).unwrap();
            port.send_data(&s, PacketType::Acl, ACL, 9).unwrap();
        }
        let expected = if reset {
            c.after_reset(&s);
            XportError::Io
        } else {
            u.vanish();
            let mut port = c.port(&mut u, &s, mapped, NoWake);
            assert_eq!(port.recv(&s), Err(XportError::Gone));
            assert_eq!(port.service_tx(), Err(XportError::Gone));
            XportError::Gone
        };
        assert_eq!(c.take_sent(), Some((9, Err(expected))));
        assert_eq!(c.take_sent(), None);
    }
}
#[test]
fn oversize_body_is_not_decoded_as_a_packet() {
    let (s, mut u) = world(Profile::Plain, 400);
    let mut tx = [0; 10];
    let mut rx = [0; 257];
    let mut c = hci_uart::Controller::new(&mut rx, &mut tx, fast()).unwrap();
    s.run(c.start(&mut u, &s)).unwrap();
    u.serial.rx.extend([2, 1, 0, 2, 1]);
    u.serial.rx.extend([4; 258]);
    u.serial.rx.extend([4, 0xff, 2, 0xfe, 0xfd]);
    let mut port = c.port(&mut u, &s, mapped, NoWake);
    s.run(port.open(&s)).unwrap();
    assert_eq!(port.recv(&s), Err(XportError::Corrupt));
    assert_eq!(port.recv(&s), Ok(None));
    let p = port.recv(&s).unwrap().unwrap();
    assert_eq!(p.bytes, [0xff, 2, 0xfe, 0xfd]);
}
#[test]
fn ibs_arbitration_and_stale_acks() {
    let mut now = hw::Instant::ZERO;
    let mut ibs = Ibs::new(hci_uart::ibs::Policy {
        idle: ms(2),
        retransmit: us(100),
        attempts: 2,
    });
    ibs.received(now, Signal::Ack);
    assert!(ibs.asleep());
    assert_eq!(ibs.action(now, true, false), Ok(Action::Send(Signal::Wake)));
    assert_eq!(ibs.tx(), Tx::Asleep);
    ibs.sent(now, Signal::Wake);
    assert_eq!(ibs.action(now, true, false), Ok(Action::Idle));
    ibs.received(now, Signal::Wake);
    assert_eq!(ibs.action(now, true, false), Ok(Action::Send(Signal::Ack)));
    ibs.sent(now, Signal::Ack);
    assert!(ibs.receiving());
    now = now.saturating_add(us(100));
    assert_eq!(ibs.action(now, true, false), Ok(Action::Send(Signal::Wake)));
    ibs.sent(now, Signal::Wake);
    now = now.saturating_add(us(100));
    assert_eq!(
        ibs.action(now, true, false),
        Err(Error::Device(Fault::Wake))
    );
    ibs.received(now, Signal::Ack);
    assert_eq!(ibs.action(now, true, false), Ok(Action::Data));
    assert_eq!(
        ibs.action(now, false, true),
        Ok(Action::Send(Signal::Sleep))
    );
    ibs.sent(now, Signal::Sleep);
    assert!(!ibs.asleep());
    ibs.received(now, Signal::Sleep);
    assert!(ibs.asleep());
}
#[test]
fn wake_retransmit_sleep_and_synthetic_wake() {
    let (s, mut u) = world(Profile::Qualcomm, 3);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    ready_qca(&mut c, &s, &mut u);
    u.inject(Inject::IgnoreWake(1));
    {
        let mut port = c.port(&mut u, &s, mapped, NoWake);
        s.run(port.open(&s)).unwrap();
        port.send_data(&s, PacketType::Acl, ACL, 11).unwrap();
        assert_eq!(port.controller().ibs().unwrap().tx(), Tx::Waking);
        assert_eq!(port.recv(&s), Ok(None));
        s.advance(us(80));
        port.service_tx().unwrap();
        for _ in 0..6 {
            assert_eq!(port.recv(&s), Ok(None));
        }
        assert_eq!(port.take_sent(), Some((11, Ok(()))));
        assert_eq!(port.controller().ibs().unwrap().tx(), Tx::Awake);
        s.advance(ms(2));
        port.service_tx().unwrap();
        assert!(port.controller().ibs().unwrap().asleep());
        s.run(port.suspend(&s, |_| panic!())).unwrap();
        assert_eq!(port.recv(&s), Err(XportError::NotOpen));
        port.wake_indication().unwrap();
        s.run(port.resume(&s)).unwrap();
        assert!(port.controller().ibs().unwrap().receiving());
    }
    assert_eq!(u.serial.peer.controls, [0xfd, 0xfd, 0xfe, 0xfc]);
    assert_eq!(u.serial.peer.data, [(PacketType::Acl, FRAME.to_vec())]);
    assert_eq!(u.serial.peer.errors, 0);
    u.serial.rx.push_back(0xfe);
    let mut port = c.port(&mut u, &s, mapped, NoWake);
    s.run(port.suspend(&s, |_| panic!())).unwrap();
    s.run(port.resume(&s)).unwrap();
    assert!(port.controller().ibs().unwrap().asleep());
}
#[test]
fn unsolicited_wake_waits_for_packet_boundary() {
    let (s, mut u) = world(Profile::Qualcomm, 2);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    ready_qca(&mut c, &s, &mut u);
    {
        let mut port = c.port(&mut u, &s, mapped, NoWake);
        s.run(port.open(&s)).unwrap();
        port.send_data(&s, PacketType::Acl, ACL, 42).unwrap();
        assert_eq!(port.recv(&s), Ok(None));
    }
    u.serial.rx.push_back(0xfd);
    {
        let mut port = c.port(&mut u, &s, mapped, NoWake);
        for _ in 0..6 {
            assert_eq!(port.recv(&s), Ok(None));
        }
        assert_eq!(port.take_sent(), Some((42, Ok(()))));
        assert!(matches!(
            s.run(port.suspend(&s, |_| panic!())),
            Err(Error::Timeout {
                waiting_for: Wait::Suspend,
                ..
            })
        ));
        assert_eq!(port.controller().state(), State::Running);
    }
    assert_eq!(u.serial.peer.controls, [0xfd, 0xfc, 0xfe]);
    assert_eq!(u.serial.peer.data, [(PacketType::Acl, FRAME.to_vec())]);
    let start = u.serial.tx.len() - 13;
    assert_eq!(&u.serial.tx[start + 2..start + 11], &FRAME);
}
#[test]
fn wake_timeout_cancels_queued_payload() {
    let (s, mut u) = world(Profile::Qualcomm, 2);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    ready_qca(&mut c, &s, &mut u);
    u.inject(Inject::IgnoreWake(5));
    let mut port = c.port(&mut u, &s, mapped, NoWake);
    s.run(port.open(&s)).unwrap();
    port.send_data(&s, PacketType::Acl, ACL, 10).unwrap();
    assert_eq!(
        s.run(port.suspend(&s, |_| {})),
        Err(Error::Invalid(Invalid::State))
    );
    for _ in 1..fast().retries.wake {
        s.advance(us(80));
        port.service_tx().unwrap();
    }
    s.advance(us(80));
    assert_eq!(port.service_tx(), Err(XportError::Timeout));
    assert_eq!(port.take_sent(), Some((10, Err(XportError::Timeout))));
    assert_eq!(port.take_sent(), None);
}
#[test]
fn host_stack_connect_and_acl_completion() {
    for profile in [Profile::Plain, Profile::Qualcomm] {
        let (s, mut u) = world(profile, 6);
        let peer = u.config().hci.peers[0].bdaddr;
        let mut buffers = Buffers::new();
        let mut c = buffers.controller();
        if profile == Profile::Plain {
            s.run(c.start(&mut u, &s)).unwrap();
        } else {
            ready_qca(&mut c, &s, &mut u);
        }
        let mut control = Control::new(bt_hci::Config::with_quirks(c.detected().unwrap().quirks));
        let mut data = Data::<3>::new();
        let connection = {
            let mut port = c.port(&mut u, &s, command_only, NoWake);
            let mut link = Link::new(&mut port, &mut data, |_, _| {});
            let info = s
                .run_within(ms(100), control.up(&s, &mut link))
                .unwrap()
                .unwrap();
            assert_eq!(info.acl_mtu, 1021);
            s.run(control.create_connection(&s, &mut link, peer))
                .unwrap()
        };
        let mut frame = FRAME;
        frame[..2].copy_from_slice(&(connection.handle | 0x2000).to_le_bytes());
        let mut port = c.port(
            &mut u,
            &s,
            |seg, dst| {
                assert_eq!(seg, ACL);
                dst.copy_from_slice(&frame);
                true
            },
            NoWake,
        );
        data.send(&s, &mut port, PacketType::Acl, connection.handle, ACL, 77)
            .unwrap();
        let mut echo = false;
        for _ in 0..20 {
            if let Some(Inbound::Acl { header, payload }) = Demux::new(&mut control, &mut data)
                .poll(&s, &mut port)
                .unwrap()
            {
                assert_eq!(header.handle, connection.handle);
                assert_eq!(payload, &frame[4..]);
                echo = true;
            }
        }
        assert!(echo);
        assert_eq!(port.take_sent(), Some((77, Ok(()))));
        assert_eq!(data.stats().acl_tx, 1);
        assert_eq!(data.stats().acl_rx, 1);
        let mut link = Link::new(&mut port, &mut data, |_, _| {});
        s.run(control.disconnect_user(&s, &mut link, connection.handle))
            .unwrap();
        s.run(control.close(&s, &mut link)).unwrap();
        assert_eq!(c.state(), State::Ready);
        assert_eq!(u.serial.peer.errors, 0);
    }
}
