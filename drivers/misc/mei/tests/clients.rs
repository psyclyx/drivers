//! Connections against the model: connect, send, receive (fragmented both
//! ways), single-receive-buffer credits, fixed-address clients (the MKHI
//! smoke test), virtual tags, notifications, firmware-initiated
//! disconnects and client additions, and the sync primitives driven
//! without an executor.

mod common;

use core::cell::RefCell;

use common::*;
use hw::time::ms;
use mei::wire::hbm::{ClientProperties, Request, Status};
use mei::{
    BusEvent, ClientEventKind, ConnEvent, ConnState, Error, Escalation, Fault, Inbound, Invalid,
    Rx, Tx, Uuid, Wait,
};
use mei_model::{
    App, ECHO_UUID, FwClient, MKHI_GEN_GET_FW_VERSION_CMD, MKHI_GEN_GROUP_ID, ModelConfig,
    SINK_UUID, SRB_UUID,
};

fn up() -> (S, Ctrl) {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    (sim, ctrl)
}

#[test]
fn echo_round_trip() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    assert_eq!(c.host_id(), 1);
    assert_eq!(c.me_addr(), 3);
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert!(c.is_connected());
    assert_eq!(sim.with_device(|m, _| m.connections()), [(3, 1)]);
    sim.run(ctrl.send(&sim, &mut c, b"hello, ME", &mut nothing_else))
        .unwrap();
    let mut buf = [0u8; 64];
    let n = sim
        .run(ctrl.recv(&sim, &mut c, &mut buf, &mut nothing_else))
        .unwrap();
    assert_eq!(&buf[..n], b"hello, ME");
    sim.run(ctrl.disconnect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert_eq!(c.state(), ConnState::Disconnected);
    assert_eq!(sim.with_device(|m, _| m.connections()), []);
    ctrl.close(c);
    // The host address is free again.
    assert_eq!(ctrl.open(&ECHO_UUID).unwrap().host_id(), 1);
}

#[test]
fn long_messages_are_fragmented_both_ways() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    let msg: Vec<u8> = (0..1500u32).map(|i| (i * 7) as u8).collect();
    sim.run(ctrl.send(&sim, &mut c, &msg, &mut nothing_else))
        .unwrap();
    sim.advance(ms(1));
    // 128 slots: 508 bytes per fragment after the header.
    assert_eq!(sim.with_device(|m, _| m.stats.client_fragments), 3);
    assert_eq!(sim.with_device(|m, _| m.messages[0].2.clone()), msg);
    let mut buf = vec![0u8; 4096];
    let n = sim
        .run(ctrl.recv(&sim, &mut c, &mut buf, &mut nothing_else))
        .unwrap();
    assert_eq!(&buf[..n], &msg[..]);
    // A buffer too small: the message is discarded, the error says how long.
    sim.run(ctrl.send(&sim, &mut c, &msg, &mut nothing_else))
        .unwrap();
    let mut small = [0u8; 100];
    let e = sim
        .run(ctrl.recv(&sim, &mut c, &mut small, &mut nothing_else))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::MessageOverflow { len: 1500 }));
    assert_eq!(ctrl.escalation(&e), Escalation::None);
}

#[test]
fn over_mtu_is_refused_before_any_io() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&SINK_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert_eq!(
        ctrl.write(&mut c, &[0; 65]),
        Err(Error::Invalid(Invalid::TooLong { len: 65, mtu: 64 }))
    );
}

#[test]
fn a_sink_never_answers_and_recv_times_out() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&SINK_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    sim.run(ctrl.send(&sim, &mut c, b"x", &mut nothing_else))
        .unwrap();
    let mut buf = [0u8; 8];
    let e = sim
        .run(ctrl.recv(&sim, &mut c, &mut buf, &mut nothing_else))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Receive,
            ..
        }
    ));
    assert!(c.read_pending(), "the grant stays out");
    // A second message only after a credit from the firmware.
    assert_eq!(c.tx_credits(), 1);
}

#[test]
fn single_receive_buffer_credits_belong_to_the_client() {
    let (sim, mut ctrl) = up();
    let mut a = ctrl.open(&SRB_UUID).unwrap();
    let mut b = ctrl.open(&SRB_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut a, &mut nothing_else))
        .unwrap();
    // The client's one credit arrives (host address 0) while b connects.
    let seen = RefCell::new(Vec::new());
    sim.run(ctrl.connect(&sim, &mut b, &mut |ib| {
        seen.borrow_mut().push(format!("{ib:?}"));
    }))
    .unwrap();
    assert_eq!(a.tx_credits(), 0);
    assert_eq!(ctrl.clients().by_addr(5).unwrap().tx_creds, 1);
    // Either connection may spend it; the other then waits.
    assert_eq!(ctrl.write(&mut a, b"one").unwrap(), Tx::Done);
    assert_eq!(ctrl.write(&mut b, b"two").unwrap(), Tx::NoCredit);
    let mut buf = [0u8; 8];
    let n = sim
        .run(ctrl.recv(&sim, &mut a, &mut buf, &mut |_| {}))
        .unwrap();
    assert_eq!(&buf[..n], b"one");
    sim.run(ctrl.send(&sim, &mut b, b"two", &mut |_| {}))
        .unwrap();
}

/// The MKHI smoke test: what Linux's `mei_fwver()` does through the
/// fixed-address MKHI client, from outside the crate.
#[test]
fn mkhi_firmware_version_through_the_fixed_client() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&Uuid::MKHIF_FIX).unwrap();
    assert!(c.is_fixed());
    assert_eq!(c.host_addr(), 0);
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    // No HBM for a fixed-address client.
    assert!(!sim.with_device(|m, _| {
        m.hbm_log
            .iter()
            .any(|r| matches!(r, Request::Connect { .. }))
    }));
    let req = [MKHI_GEN_GROUP_ID, MKHI_GEN_GET_FW_VERSION_CMD, 0, 0];
    sim.run(ctrl.send(&sim, &mut c, &req, &mut nothing_else))
        .unwrap();
    let mut buf = [0u8; 64];
    let n = sim
        .run(ctrl.recv(&sim, &mut c, &mut buf, &mut nothing_else))
        .unwrap();
    // struct mkhi_msg_hdr + three struct mkhi_fw_ver_block.
    assert_eq!(n, 4 + 3 * 8);
    assert_eq!(&buf[..4], &[0xff, 0x82, 0, 0]);
    let major = buf[4 + 2];
    let build = u16::from_le_bytes([buf[4 + 4], buf[4 + 5]]);
    let hotfix = u16::from_le_bytes([buf[4 + 6], buf[4 + 7]]);
    assert_eq!((major, hotfix, build), (15, 30, 2164));
    sim.run(ctrl.disconnect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert_eq!(c.state(), ConnState::Disconnected);
}

#[test]
fn a_refused_connect_is_a_fault_and_leaves_disconnect_reply() {
    let (sim, mut ctrl) = up();
    sim.with_device(|m, _| m.inject(mei_model::Fault::ConnectStatus(Status::REJECTED)));
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    let e = sim
        .run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::Connect(Status::REJECTED)));
    assert_eq!(c.state(), ConnState::DisconnectReply);
    // NOT_FOUND removes the client from the table (Linux rescans).
    sim.with_device(|m, _| {
        m.clear_faults();
        m.inject(mei_model::Fault::ConnectStatus(Status::CLIENT_NOT_FOUND));
    });
    let e = sim
        .run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::Connect(Status::CLIENT_NOT_FOUND)));
    assert!(ctrl.clients().by_uuid(&ECHO_UUID).is_none());
}

#[test]
fn a_connect_timeout_escalates_to_disconnect_on_a_dot_me() {
    let (sim, mut ctrl) = up();
    sim.with_device(|m, _| {
        m.inject(mei_model::Fault::DropHbm(
            mei::wire::hbm::cmd::CLIENT_CONNECT_REQ,
        ));
    });
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    let e = sim
        .run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Connect,
            ..
        }
    ));
    assert_eq!(ctrl.escalation(&e), Escalation::Disconnect);
    assert_eq!(c.state(), ConnState::DisconnectRequired);
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.disconnect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert!(c.is_connected());
}

#[test]
fn a_firmware_disconnect_is_answered() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    sim.with_device(|m, _| m.fw_disconnect(3, 1));
    sim.advance(ms(1));
    let ev = match ctrl.poll().unwrap() {
        Some(Inbound::Client(ev)) => ev,
        other => panic!("{other:?}"),
    };
    assert_eq!(ev.kind, ClientEventKind::DisconnectRequest);
    assert_eq!(c.on_event(&ev), Some(ConnEvent::DisconnectRequested));
    assert_eq!(ctrl.disconnect_reply(&mut c).unwrap(), Tx::Done);
    sim.advance(ms(1));
    assert_eq!(sim.with_device(|m, _| m.connections()), []);
    assert_eq!(c.state(), ConnState::Disconnected);
    // recv on a connection the ME is dropping ends at once.
    let mut d = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut d, &mut nothing_else))
        .unwrap();
    sim.with_device(|m, _| m.fw_disconnect(3, d.host_id()));
    let mut buf = [0u8; 8];
    assert_eq!(
        sim.run(ctrl.recv(&sim, &mut d, &mut buf, &mut nothing_else)),
        Err(Error::Device(Fault::Disconnected))
    );
}

#[test]
fn virtual_tags_ride_in_an_extended_header() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    c.set_vtag(5);
    sim.run(ctrl.send(&sim, &mut c, b"tagged", &mut nothing_else))
        .unwrap();
    sim.advance(ms(1));
    assert_eq!(sim.with_device(|m, _| m.messages[0].2.clone()), b"tagged");
    let mut buf = [0u8; 16];
    let n = sim
        .run(ctrl.recv(&sim, &mut c, &mut buf, &mut nothing_else))
        .unwrap();
    assert_eq!(&buf[..n], b"tagged");
}

#[test]
fn notifications() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert_eq!(ctrl.notify_start(&mut c, true).unwrap(), Tx::Done);
    sim.advance(ms(1));
    let mut evs = Vec::new();
    while let Some(Inbound::Client(ev)) = ctrl.poll().unwrap() {
        evs.push(c.on_event(&ev));
    }
    assert_eq!(
        evs,
        [Some(ConnEvent::Notify {
            status: Status::SUCCESS,
            enabled: true
        })]
    );
    assert!(c.notifications());
    sim.with_device(|m, _| m.notify(3, 1));
    sim.advance(ms(1));
    let Some(Inbound::Client(ev)) = ctrl.poll().unwrap() else {
        panic!()
    };
    assert_eq!(c.on_event(&ev), Some(ConnEvent::Notification));
}

#[test]
fn a_client_added_later_is_reported_and_answered() {
    let (sim, mut ctrl) = up();
    let props = ClientProperties {
        uuid: Uuid([0x42; 16]),
        max_connections: 1,
        max_msg_length: 32,
        ..ClientProperties::default()
    };
    sim.with_device(|m, _| {
        m.add_client(FwClient {
            addr: 11,
            props,
            app: App::Echo,
        });
    });
    sim.advance(ms(1));
    assert_eq!(
        ctrl.poll().unwrap(),
        Some(Inbound::Bus(BusEvent::ClientAdded {
            me_addr: 11,
            added: true
        }))
    );
    assert!(ctrl.clients().by_addr(11).is_some());
    sim.advance(ms(1));
    assert!(
        sim.with_device(|m, _| m.hbm_log.contains(&Request::AddClientResponse {
            me_addr: 11,
            status: Status::SUCCESS
        }))
    );
}

/// The sync primitives from the caller's own loop, no future anywhere:
/// what an IPC-driven embedder does.
#[test]
fn sync_primitives_without_an_executor() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    let mut buf = [0u8; 64];
    let mut got = None;
    let mut sent = false;
    let mut steps = 0;
    while got.is_none() {
        steps += 1;
        assert!(steps < 1000, "no progress");
        if c.state() == ConnState::Initializing {
            ctrl.connect_start(&mut c).unwrap();
        }
        while let Some(ib) = ctrl.poll().unwrap() {
            match ib {
                Inbound::Client(ev) => {
                    c.on_event(&ev);
                }
                Inbound::Data(f) => {
                    if let Rx::Complete(n) = c.on_data(&f, &mut buf) {
                        got = Some(n);
                    }
                }
                Inbound::Bus(e) => panic!("{e:?}"),
            }
        }
        if c.is_connected() && !sent {
            sent = ctrl.write(&mut c, b"ping").unwrap() == Tx::Done;
        }
        if sent && !c.read_pending() && got.is_none() {
            ctrl.read_start(&mut c).unwrap();
        }
        sim.advance(hw::time::us(10));
    }
    assert_eq!(&buf[..got.unwrap()], b"ping");
}

#[test]
fn connections_are_stale_after_a_reset() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    let g = ctrl.generation();
    sim.run(ctrl.reset(&sim)).unwrap();
    assert_eq!(ctrl.generation(), g + 1);
    assert_eq!(
        ctrl.write(&mut c, b"x"),
        Err(Error::Invalid(Invalid::Stale))
    );
    // A new connection works; the old one's host address was released.
    let mut d = ctrl.open(&ECHO_UUID).unwrap();
    assert_eq!(d.host_id(), 1);
    sim.run(ctrl.connect(&sim, &mut d, &mut nothing_else))
        .unwrap();
    ctrl.close(c);
    assert_eq!(ctrl.open(&SINK_UUID).unwrap().host_id(), 2);
}

#[test]
fn unknown_clients_and_states_are_refused() {
    let (sim, mut ctrl) = up();
    assert_eq!(
        ctrl.open(&Uuid([9; 16])).unwrap_err(),
        Error::Invalid(Invalid::NoSuchClient)
    );
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    assert_eq!(
        ctrl.write(&mut c, b"x"),
        Err(Error::Invalid(Invalid::ConnectionState))
    );
    assert_eq!(
        ctrl.read_start(&mut c),
        Err(Error::Invalid(Invalid::ConnectionState))
    );
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert_eq!(ctrl.read_start(&mut c).unwrap(), Tx::Done);
    assert_eq!(
        ctrl.read_start(&mut c),
        Err(Error::Invalid(Invalid::ReadPending))
    );
    // The host buffer is not drained yet: the next control message waits.
    assert_eq!(ctrl.disconnect_start(&mut c).unwrap(), Tx::Busy);
    let _ = ClientEventKind::FlowControl;
}
