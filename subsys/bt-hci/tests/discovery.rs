//! Inquiry, LE scanning, connections and the ACL data path with its
//! credits, against the model.

mod common;

use bt_hci::wire::data::{ACL_START, AclHeader};
use bt_hci::wire::event::InquiryResponse;
use bt_hci::{AdvSummary, Inbound, TxError};
use bt_hci::{
    BdAddr, Config, Error, Event, Fault, LinkType, Opcode, PacketType, Unsupported, Wait,
};
use bt_hci_model::ModelConfig;
use common::*;
use hw::{DmaBuffer, Segment};

fn peer() -> BdAddr {
    BdAddr::from_msb([0x00, 0x11, 0x22, 0x33, 0x44, 0x55])
}
fn le_peer() -> BdAddr {
    BdAddr::from_msb([0xc0, 0xde, 0x00, 0x00, 0xbe, 0xef])
}

#[test]
fn inquiry_collects_extended_results() {
    let mut m = ModelConfig::dual_mode();
    m.peers.push(bt_hci_model::Peer {
        bdaddr: BdAddr::from_msb([0, 0, 0, 0, 0, 7]),
        dev_class: [0, 0, 0],
        rssi: -80,
        connectable: false,
    });
    let (sim, mut hci) = bring_up(m, Config::LINUX);
    let mut out = [InquiryResponse::default(); 8];
    let t0 = sim.now();
    let n = sim.run(hci.inquiry(&sim, 4, 0, &mut out)).unwrap();
    assert_eq!(n, 2);
    assert_eq!(out[0].bdaddr, peer());
    assert_eq!(out[0].rssi, Some(-60));
    // Extended Inquiry Result (mode 2): SSP mode set.
    assert_eq!(out[0].ssp_mode, 1);
    assert_eq!(out[1].rssi, Some(-80));
    // The inquiry ran its full length in virtual time.
    assert!(sim.now().since(t0) >= core::time::Duration::from_millis(4 * 1280));
    assert!(sim.run(hci.inquiry(&sim, 61, 0, &mut out)).is_err());
}

#[test]
fn le_scan_needs_le_enabled_and_reports() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), Config::LINUX);
    let mut out = [AdvSummary::default(); 4];
    assert_eq!(
        sim.run(hci.le_scan(&sim, true, ms(500), &mut out)),
        Err(Error::Unsupported(Unsupported::Le))
    );
    sim.run(hci.set_le_enabled(&sim, true)).unwrap();
    let n = sim.run(hci.le_scan(&sim, true, ms(500), &mut out)).unwrap();
    assert_eq!(n, 1);
    assert_eq!(out[0].addr, le_peer());
    assert_eq!(out[0].addr_type, 1);
    // The scan response (no data) replaced the advertisement: latest wins.
    assert_eq!(out[0].evt_type, 0x04);
    let ops = opcodes(&hci);
    assert_eq!(&ops[ops.len() - 3..], &[0x200b, 0x200c, 0x200c]);
}

#[test]
fn passive_scan_keeps_advertising_data() {
    let (sim, mut hci) = bring_up(ModelConfig::le_only(), Config::LINUX);
    let mut out = [AdvSummary::default(); 4];
    let n = sim
        .run(hci.le_scan(&sim, false, ms(300), &mut out))
        .unwrap();
    assert_eq!(n, 1);
    assert_eq!(
        out[0].data(),
        &[0x02, 0x01, 0x06, 0x05, 0x09, b'p', b'u', b'r', b'e']
    );
    assert_eq!(out[0].rssi, -70);
}

#[test]
fn extended_scan_where_legacy_is_refused() {
    let mut m = ModelConfig::le_only();
    m.le_features[1] |= 0x10;
    m.commands.as_mut().unwrap()[37] |= 0x60;
    let (sim, mut hci) = bring_up(m, Config::LINUX);
    for (active, kind) in [(false, 0), (true, 4)] {
        let mut out = [AdvSummary::default(); 4];
        let n = sim
            .run(hci.le_scan(&sim, active, ms(300), &mut out))
            .unwrap();
        assert_eq!(n, 1);
        assert_eq!((out[0].addr, out[0].addr_type), (le_peer(), 1));
        assert_eq!((out[0].rssi, out[0].evt_type), (-70, kind));
        assert_eq!(out[0].data().is_empty(), active);
        let ops = opcodes(&hci);
        assert_eq!(&ops[ops.len() - 3..], &[0x2041, 0x2042, 0x2042]);
    }
}

#[test]
fn acl_connection_credits_and_disconnect() {
    let mut m = ModelConfig::dual_mode();
    m.acl_echo = true;
    let (sim, mut hci) = bring_up(m, Config::LINUX);
    let c = sim.run(hci.create_connection(&sim, peer())).unwrap();
    assert_eq!(c.status, 0);
    assert_eq!(c.bdaddr, peer());
    let h = c.handle;
    assert_eq!(hci.flow().conn(h).unwrap().link, LinkType::Acl);
    // Lay out one ACL packet per buffer and send until the pool is empty.
    let mut buf = sim.alloc(16 * 64, 64);
    let payload = [0xa5u8; 20];
    let mut sent = 0;
    loop {
        let off = sent * 64;
        let hdr = AclHeader {
            handle: h,
            pb: ACL_START,
            bc: 0,
            dlen: payload.len() as u16,
        };
        buf.write_bytes(off, &hdr.to_bytes());
        buf.write_bytes(off + 4, &payload);
        let seg = Segment::new(buf.bus_addr_at(off), 24);
        match hci.send_data(&sim, PacketType::Acl, h, seg, sent as u32) {
            Ok(()) => sent += 1,
            Err(TxError::NoCredit) => break,
            Err(e) => panic!("{e:?}"),
        }
    }
    assert_eq!(sent, 8);
    assert_eq!(hci.flow().acl.cnt, 0);
    assert_eq!(hci.flow().conn(h).unwrap().sent, 8);
    assert_eq!(
        hci.send_data(
            &sim,
            PacketType::Acl,
            0x77,
            Segment::new(buf.bus_addr(), 24),
            0
        ),
        Err(TxError::UnknownHandle)
    );
    // Number Of Completed Packets returns every credit; the echo comes back.
    sim.advance(ms(5));
    let mut nocp = 0;
    let mut echoed = 0;
    while let Some(p) = hci.poll(&sim).unwrap() {
        match p {
            Inbound::Event(Event::NumCompPkts(n)) => {
                nocp += n.iter().map(|(_, c)| u32::from(c)).sum::<u32>();
            }
            Inbound::Acl { header, payload: p } => {
                assert_eq!(header.handle, h);
                assert_eq!(p, &payload);
                echoed += 1;
            }
            _ => {}
        }
    }
    assert_eq!((nocp, echoed), (8, 8));
    assert_eq!(hci.flow().acl.cnt, 8);
    let mut tokens = 0;
    while hci.take_sent().is_some() {
        tokens += 1;
    }
    assert_eq!(tokens, 8);
    assert!(hci.transport().with(|c| c.acl_in_flight_max) <= 8);
    let reason = sim.run(hci.disconnect_user(&sim, h)).unwrap();
    assert_eq!(reason, 0x16);
    assert!(hci.flow().conn(h).is_none());
    assert_eq!(
        sim.run(hci.disconnect_user(&sim, h)),
        Err(Error::Invalid(bt_hci::Invalid::Handle(h)))
    );
}

#[test]
fn disconnect_returns_in_flight_credits() {
    let mut m = ModelConfig::dual_mode();
    m.nocp_latency = ms(10_000);
    let (sim, mut hci) = bring_up(m, Config::LINUX);
    let h = sim.run(hci.create_connection(&sim, peer())).unwrap().handle;
    let mut buf = sim.alloc(64, 8);
    buf.write_bytes(
        0,
        &AclHeader {
            handle: h,
            pb: ACL_START,
            bc: 0,
            dlen: 0,
        }
        .to_bytes(),
    );
    for i in 0..3 {
        hci.send_data(&sim, PacketType::Acl, h, Segment::new(buf.bus_addr(), 4), i)
            .unwrap();
    }
    assert_eq!(hci.flow().acl.cnt, 5);
    // The remote drops the link: hci_conn_del gives the 3 back.
    hci.transport().with(|c| c.remote_disconnect(h, 0));
    while hci.poll(&sim).unwrap().is_some() {}
    assert_eq!(hci.flow().acl.cnt, 8);
    assert!(hci.flow().conn(h).is_none());
}

#[test]
fn page_timeout_is_a_status() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), Config::LINUX);
    let r = sim.run(hci.create_connection(&sim, BdAddr::from_msb([9, 9, 9, 9, 9, 9])));
    assert_eq!(
        r,
        Err(Error::Device(Fault::Status {
            opcode: Opcode::CREATE_CONN,
            status: 0x04
        }))
    );
    assert_eq!(hci.flow().conns().count(), 0);
}

#[test]
fn le_connection_and_cancel_on_timeout() {
    let cfg = Config {
        timeouts: fast(),
        ..Config::LINUX
    };
    let (sim, mut hci) = bring_up(ModelConfig::le_only(), cfg);
    let c = sim
        .run(hci.le_create_connection(&sim, 1, le_peer()))
        .unwrap();
    assert_eq!(c.status, 0);
    assert_eq!(c.peer_addr, le_peer());
    assert_eq!(c.supervision_timeout, 0x2a);
    assert_eq!(hci.flow().conn(c.handle).unwrap().link, LinkType::Le);
    // LE buffers are separate from ACL here.
    let mut buf = sim.alloc(64, 8);
    buf.write_bytes(
        0,
        &AclHeader {
            handle: c.handle,
            pb: 0,
            bc: 0,
            dlen: 0,
        }
        .to_bytes(),
    );
    hci.send_data(
        &sim,
        PacketType::Acl,
        c.handle,
        Segment::new(buf.bus_addr(), 4),
        1,
    )
    .unwrap();
    assert_eq!(hci.flow().le.cnt, 3);
    // Nobody advertises at this address: the attempt times out and is cancelled.
    let r = sim.run(hci.le_create_connection(&sim, 0, BdAddr::from_msb([1, 2, 3, 4, 5, 6])));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Event {
                opcode: Opcode::LE_CREATE_CONN,
                event: 0x01
            },
            ..
        })
    ));
    assert_eq!(*opcodes(&hci).last().unwrap(), 0x200e);
    // The cancel's LE Connection Complete (status 0x02) reaches the caller.
    sim.advance(ms(1));
    let mut saw = false;
    while let Some(p) = hci.poll(&sim).unwrap() {
        if let Inbound::Event(Event::Le(bt_hci::LeEvent::ConnComplete(c))) = p {
            assert_eq!(c.status, 0x02);
            saw = true;
        }
    }
    assert!(saw);
}

#[test]
fn unsolicited_traffic_during_commands_is_kept() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), Config::LINUX);
    let h = sim.run(hci.create_connection(&sim, peer())).unwrap().handle;
    // The remote sends data while the host runs a command.
    hci.transport().with(|c| c.remote_acl(h, b"hello", 0));
    sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[])).unwrap();
    match hci.poll(&sim).unwrap() {
        Some(Inbound::Acl { header, payload }) => {
            assert_eq!(header.handle, h);
            assert_eq!(payload, b"hello");
        }
        other => panic!("{other:?}"),
    }
    assert!(hci.poll(&sim).unwrap().is_none());
}

/// `create_connection_start` returns a `Connecting` the caller waits on
/// without lending the transport to a control-path future: while the
/// BR/EDR page runs, data keeps flowing on an LE connection and its
/// completions come back; the Connection Complete is picked out of the
/// same event stream by `Connecting::on_event`.
#[test]
fn connecting_is_a_value_the_data_path_runs_beside() {
    let mut m = ModelConfig::dual_mode();
    m.acl_echo = true;
    let (sim, mut hci) = bring_up(m, Config::LINUX);
    sim.run(hci.set_le_enabled(&sim, true)).unwrap();
    let le = sim
        .run(hci.le_create_connection(&sim, 1, le_peer()))
        .unwrap()
        .handle;
    let pending = {
        let (ctl, mut link) = hci.split();
        sim.run(ctl.create_connection_start(&sim, &mut link, peer()))
            .unwrap()
    };
    assert_eq!(pending.cancel_opcode(), Opcode::CREATE_CONN_CANCEL);
    let mut buf = sim.alloc(64, 8);
    let hdr = AclHeader {
        handle: le,
        pb: ACL_START,
        bc: 0,
        dlen: 0,
    };
    buf.write_bytes(0, &hdr.to_bytes());
    let (mut sent, mut connected) = (0u32, None);
    while connected.is_none() {
        assert!(
            !pending.expired(sim.now()),
            "bounded by HCI_ACL_CONN_TIMEOUT"
        );
        // The data path, uninterrupted by the wait.
        if hci
            .send_data(
                &sim,
                PacketType::Acl,
                le,
                Segment::new(buf.bus_addr(), 4),
                sent,
            )
            .is_ok()
        {
            sent += 1;
        }
        while let Some(p) = hci.poll(&sim).unwrap() {
            if let Inbound::Event(e) = p
                && let Some(r) = pending.on_event(&e)
            {
                connected = Some(r.unwrap());
            }
        }
        sim.advance(ms(1));
    }
    let Some(bt_hci::Connected::Acl(c)) = connected else {
        panic!("{connected:?}")
    };
    assert_eq!(c.bdaddr, peer());
    assert!(hci.flow().conn(c.handle).is_some());
    assert!(sent > 0, "LE data went out while the page ran");
}
