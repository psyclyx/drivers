//! The dongle over the USB model: enumeration, probe, bring-up through
//! the control/interrupt endpoints, ACL over bulk with reassembly, the
//! id-table rules that change the request or the quirks, unplug.

mod common;

use bt_hci::wire::data::{ACL_START, AclHeader};
use bt_hci::{BdAddr, Error, Event, PacketType, Quirks, State, Transport};
use bt_hci::{Inbound, TxError};
use bt_hci_model::ModelConfig;
use btusb::{Decline, Setup, Unsupported};
use btusb_model::UsbOptions;
use common::*;
use hw::{DmaBuffer, Segment};

fn peer() -> BdAddr {
    BdAddr::from_msb([0x00, 0x11, 0x22, 0x33, 0x44, 0x55])
}

#[test]
fn generic_dongle_comes_up() {
    let w = bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()));
    assert_eq!(w.hci.state(), State::Up);
    let i = w.hci.info();
    assert_eq!(
        i.bdaddr,
        BdAddr::from_msb([0x00, 0x1a, 0x7d, 0xda, 0x71, 0x13])
    );
    assert_eq!(i.version.hci_ver, 9);
    assert_eq!(i.acl_mtu, 1021);
    // Layout: interface 0 with 0x81/0x82/0x02, SCO interface 1 with six altsettings.
    assert_eq!(w.layout.ifnum, 0);
    assert_eq!(
        (
            w.layout.intr_in.address,
            w.layout.bulk_in.address,
            w.layout.bulk_out.address
        ),
        (0x81, 0x82, 0x02)
    );
    assert_eq!(w.layout.isoc_ifnum, Some(1));
    assert_eq!(w.layout.isoc_alts, 0x3f);
    assert!(!w.layout.h4_alt);
    assert_eq!(
        (w.binding.cmdreq_type, w.binding.cmdreq, w.binding.setup),
        (0x20, 0, Setup::None)
    );
    // Every command arrived as a class request on endpoint 0, the same
    // sequence as over the direct transport.
    let (n, refused) = w.dongle(|f| (f.commands, f.refused));
    assert_eq!(refused, 0);
    assert_eq!(n as usize, w.opcodes().len());
    assert_eq!(w.opcodes()[..4], [0x0c03, 0x1003, 0x1001, 0x1009]);
    assert_eq!(w.hci.transport().stats().evt_rx as usize, w.opcodes().len());
}

#[test]
fn events_split_across_interrupt_transfers() {
    for chunk in [1, 2, 5, 16] {
        let opts = UsbOptions {
            event_chunk: chunk,
            ..UsbOptions::default()
        };
        let w = bring_up(model(ModelConfig::dual_mode(), opts));
        assert_eq!(w.hci.state(), State::Up, "chunk {chunk}");
        assert_eq!(w.hci.info().name_str(), Some("halos-bt-hci-model"));
        assert_eq!(w.hci.transport().stats().err_rx, 0);
    }
}

#[test]
fn acl_over_bulk_with_coalesced_and_split_transfers() {
    for (coalesce, acl_chunk) in [(false, 1028), (true, 1028), (true, 7), (false, 3)] {
        let mut m = ModelConfig::dual_mode();
        m.acl_echo = true;
        let opts = UsbOptions {
            coalesce,
            acl_chunk,
            ..UsbOptions::default()
        };
        let mut w = bring_up(model(m, opts));
        let sim = w.sim();
        let h = sim
            .run(w.hci.create_connection(&sim, peer()))
            .unwrap()
            .handle;
        let mut buf = sim.alloc(8 * 64, 64);
        for i in 0..8usize {
            let payload: Vec<u8> = (0..10 + i as u8).collect();
            let hdr = AclHeader {
                handle: h,
                pb: ACL_START,
                bc: 0,
                dlen: payload.len() as u16,
            };
            buf.write_bytes(i * 64, &hdr.to_bytes());
            buf.write_bytes(i * 64 + 4, &payload);
            let seg = Segment::new(buf.bus_addr_at(i * 64), 4 + payload.len() as u32);
            w.hci
                .send_data(&sim, PacketType::Acl, h, seg, i as u32)
                .unwrap();
        }
        assert_eq!(
            w.hci.send_data(
                &sim,
                PacketType::Acl,
                h,
                Segment::new(buf.bus_addr(), 4),
                99
            ),
            Err(TxError::NoCredit)
        );
        let mut got = Vec::new();
        for _ in 0..50 {
            sim.advance(ms(1));
            while let Some(p) = w.hci.poll(&sim).unwrap() {
                if let Inbound::Acl { header, payload } = p {
                    assert_eq!(header.handle, h);
                    got.push(payload.to_vec());
                }
            }
        }
        assert_eq!(got.len(), 8, "coalesce {coalesce} chunk {acl_chunk}");
        for (i, p) in got.iter().enumerate() {
            assert_eq!(p, &(0..10 + i as u8).collect::<Vec<_>>());
        }
        assert_eq!(w.hci.flow().acl.cnt, 8);
        let mut sent = 0;
        while let Some((_, r)) = w.hci.take_sent() {
            assert_eq!(r, Ok(()));
            sent += 1;
        }
        assert_eq!(sent, 8);
        assert_eq!(w.hci.transport().stats().err_rx, 0);
    }
}

#[test]
fn le_scan_over_usb() {
    let mut w = bring_up(model(
        ModelConfig::le_only(),
        UsbOptions {
            coalesce: true,
            ..UsbOptions::default()
        },
    ));
    let sim = w.sim();
    let mut out = [bt_hci::AdvSummary::default(); 4];
    let n = sim
        .run(w.hci.le_scan(&sim, false, ms(300), &mut out))
        .unwrap();
    assert_eq!(n, 1);
    assert_eq!(out[0].data()[..3], [0x02, 0x01, 0x06]);
}

#[test]
fn vendor_and_amp_request_types() {
    // Digianswer (08fd:0001) takes commands as vendor requests and resets on close.
    let opts = UsbOptions {
        cmdreq_type: 0x40,
        ..UsbOptions::default()
    };
    let w = bring_up(model(ModelConfig::dual_mode(), opts).with_ids(0x08fd, 0x0001));
    assert_eq!(w.binding.cmdreq_type, 0x40);
    assert!(w.binding.quirks.contains(Quirks::RESET_ON_CLOSE));
    assert!(!w.opcodes().contains(&0x0c03));
    assert_eq!(w.dongle(|f| f.refused), 0);
}

#[test]
fn csr_clone_detection() {
    // 0a12:0001 with bcdDevice 0x0100: RESET_ON_CLOSE by the CSR rule, the
    // CSR setup hook runs. A controller that is not CSR is a clone: the
    // quirk goes, Reset happens at init, the clone quirks are set.
    let w =
        bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()).with_ids(0x0a12, 0x0001));
    assert_eq!(w.binding.setup, Setup::Csr);
    assert!(w.binding.quirks.contains(Quirks::RESET_ON_CLOSE));
    let q = w.hci.quirks();
    assert!(!q.contains(Quirks::RESET_ON_CLOSE));
    assert!(q.contains(Quirks::BROKEN_STORED_LINK_KEY | Quirks::BROKEN_READ_VOICE_SETTING));
    let ops = w.opcodes();
    assert_eq!(ops[0], 0x1001, "setup reads the version first");
    assert!(ops.contains(&0x0c03));
    assert!(!ops.contains(&0x0c0d) && !ops.contains(&0x0c25));
    // A real CSR BlueCore (manufacturer 10, matching build numbers) keeps
    // RESET_ON_CLOSE: no Reset at init.
    let w = bring_up(model(ModelConfig::bt11(), UsbOptions::default()).with_ids(0x0a12, 0x0001));
    assert!(w.hci.quirks().contains(Quirks::RESET_ON_CLOSE));
    assert!(!w.opcodes().contains(&0x0c03));
}

#[test]
fn swave_quirks_reach_the_hci_core() {
    let w =
        bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()).with_ids(0x0c10, 0x0000));
    assert!(
        w.binding
            .quirks
            .contains(Quirks::BROKEN_LOCAL_COMMANDS | Quirks::FIXUP_INQUIRY_MODE)
    );
    assert!(!w.opcodes().contains(&0x1002));
}

#[test]
fn declined_devices() {
    let Plugged {
        mut bus,
        dev,
        config,
        cfg,
    } = world(model(ModelConfig::dual_mode(), UsbOptions::default()).with_ids(0x0a5c, 0x2033));
    let sim = bus.sim.clone();
    let r = sim.run(btusb::identify(
        &mut bus.host,
        &sim,
        &cfg,
        &dev,
        &config,
        &mut bus.scratch,
    ));
    assert_eq!(
        r.err(),
        Some(btusb::Error::Unsupported(Unsupported::Declined(
            Decline::Ignored
        )))
    );
}

#[test]
fn h4_altsetting_detected_legacy_used() {
    let w = bring_up(model(
        ModelConfig::dual_mode(),
        UsbOptions {
            h4_alt: true,
            ..UsbOptions::default()
        },
    ));
    assert!(w.layout.h4_alt);
    assert_eq!(w.dongle(|f| f.hci_alt), 0);
    assert_eq!(w.hci.state(), State::Up);
}

#[test]
fn sco_altsetting_selection() {
    let mut w = bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()));
    let sim = w.sim();
    let alt = btusb::isoc_alt(
        1,
        btusb::AirMode::Cvsd,
        w.hci.info().voice_setting,
        w.layout.isoc_alts,
        w.hci.info().sco_mtu,
        w.binding.use_alt3_for_wbs,
    );
    assert_eq!(alt, 2);
    let mut alts = [0u8; 32];
    let ucfg = w.bus.ucfg;
    let config = w.config.clone();
    sim.run(
        w.hci
            .transport_mut()
            .select_isoc_alt(&sim, &ucfg, &config, &mut alts, alt),
    )
    .unwrap();
    assert_eq!(w.dongle(|f| f.sco_alt), 2);
    assert_eq!(alts[1], 2);
    assert!(
        sim.run(
            w.hci
                .transport_mut()
                .select_isoc_alt(&sim, &ucfg, &config, &mut alts, 7)
        )
        .is_err()
    );
    // SCO data has no path: the transport says so.
    assert_eq!(
        w.hci
            .transport_mut()
            .send_data(&sim, PacketType::Sco, Segment::new(hw::BusAddr(0), 3), 0),
        Err(bt_hci::XportError::NoEndpoint)
    );
}

#[test]
fn unplug_is_controller_gone() {
    let mut w = bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()));
    let sim = w.sim();
    w.bus.host.with(|m, _| m.detach(1));
    let r = sim.run(w.hci.run(&sim, bt_hci::Opcode::READ_BD_ADDR, &[]));
    assert_eq!(r, Err(Error::Gone));
}

#[test]
fn hardware_error_event_through_usb_then_recover() {
    let mut w = bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()));
    let sim = w.sim();
    let now = sim.now().as_nanos();
    w.dongle(|f| f.ctl.inject(bt_hci_model::Fault::HardwareError(3), now));
    let mut seen = false;
    for _ in 0..5 {
        sim.advance(ms(1));
        while let Some(p) = w.hci.poll(&sim).unwrap() {
            seen |= matches!(p, Inbound::Event(Event::HardwareError { code: 3 }));
        }
    }
    assert!(seen);
    sim.run(w.hci.recover(&sim)).unwrap();
    assert_eq!(w.hci.state(), State::Up);
    // close cancelled the transfers and open resubmitted them.
    assert_eq!(w.opcodes().iter().filter(|&&o| o == 0x0c03).count(), 2);
}

/// The dongle refuses one command (a STALL on endpoint 0): the HCI core
/// gets a transport fault, the credit comes back, the next command works.
#[test]
fn refused_command_restores_the_credit() {
    let mut w = bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()));
    let sim = w.sim();
    let now = sim.now().as_nanos();
    w.dongle(|f| f.inject(btusb_model::Fault::StallCommand, now));
    let r = sim.run(w.hci.run(&sim, bt_hci::Opcode::READ_BD_ADDR, &[]));
    assert_eq!(
        r,
        Err(Error::Device(bt_hci::Fault::Transport(
            bt_hci::XportError::Io
        )))
    );
    assert!(w.hci.cmd_flow().can_send());
    assert_eq!(w.dongle(|f| f.refused), 1);
    sim.run(w.hci.run(&sim, bt_hci::Opcode::READ_BD_ADDR, &[]))
        .unwrap();
}

/// The interrupt endpoint babbles: the host halts it, reception stops
/// with a transport error, and `recover` (close + open) clears the halt
/// on the host and brings the controller back.
#[test]
fn babbling_event_endpoint_then_recover() {
    let mut w = bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()));
    let sim = w.sim();
    let now = sim.now().as_nanos();
    w.dongle(|f| f.inject(btusb_model::Fault::BabbleEvent, now));
    let r = sim.run(w.hci.run(&sim, bt_hci::Opcode::READ_BD_ADDR, &[]));
    assert_eq!(
        r,
        Err(Error::Device(bt_hci::Fault::Transport(
            bt_hci::XportError::Io
        )))
    );
    assert_eq!(
        w.hci.transport().halted(),
        [Some(usb::TransferError::Babble), None]
    );
    assert_eq!(w.hci.transport().stats().err_rx, 1);
    sim.run(w.hci.recover(&sim)).unwrap();
    assert_eq!(w.hci.transport().halted(), [None, None]);
    assert_eq!(w.hci.state(), State::Up);
    sim.run(w.hci.run(&sim, bt_hci::Opcode::READ_BD_ADDR, &[]))
        .unwrap();
}

/// A dongle that stops answering: commands fail on the bus.
#[test]
fn vanished_function() {
    let mut w = bring_up(model(ModelConfig::dual_mode(), UsbOptions::default()));
    let sim = w.sim();
    w.dongle(btusb_model::BtUsbFunction::vanish);
    assert!(
        sim.run(w.hci.run(&sim, bt_hci::Opcode::READ_BD_ADDR, &[]))
            .is_err()
    );
}
