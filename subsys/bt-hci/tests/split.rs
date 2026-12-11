//! The split itself: `Control`, `Data` and the transport as separate
//! values. Data that arrives during a long control-path wait reaches the
//! caller at once and none of it is dropped; a caller driving the sync
//! command-channel primitives keeps sending data while a command is
//! outstanding; the control futures are `Send`.

#![allow(clippy::unused_async_trait_impl)]

mod common;

use bt_hci::transport::{Packet, Transport, XportError};
use bt_hci::wire::data::{ACL_START, AclHeader};
use bt_hci::wire::event::InquiryResponse;
use bt_hci::{BdAddr, Config, Control, Data, Demux, Inbound, Link, Opcode, PacketType, State};
use bt_hci_model::{ModelConfig, ModelTransport};
use common::*;
use hw::{DmaBuffer, Segment};

fn peer() -> BdAddr {
    BdAddr::from_msb([0x00, 0x11, 0x22, 0x33, 0x44, 0x55])
}

fn up(m: ModelConfig) -> (BSim, Control, Data<8>, ModelTransport) {
    let (sim, mut x) = ModelTransport::world(m);
    let mut ctl = Control::new(Config::LINUX);
    let mut data = Data::new();
    sim.run(ctl.up(&sim, &mut Link::new(&mut x, &mut data, |_, _| {})))
        .unwrap();
    (sim, ctl, data, x)
}

/// 16 KiB of ACL data during a 5 s inquiry: every packet reaches
/// `deliver` when it arrives (the old 2 KiB backlog dropped most of it).
#[test]
fn data_flows_during_an_inquiry() {
    let (sim, mut ctl, mut data, mut x) = up(ModelConfig::dual_mode());
    let h = sim
        .run(ctl.create_connection(&sim, &mut Link::new(&mut x, &mut data, |_, _| {}), peer()))
        .unwrap()
        .handle;
    let t0 = sim.now().as_nanos();
    for i in 0..16u64 {
        let payload = [i as u8; 1000];
        x.with(|c| c.remote_acl(h, &payload, t0 + (i + 1) * 100_000_000));
    }
    let mut got = Vec::new();
    let mut out = [InquiryResponse::default(); 4];
    let clock = sim.clone();
    let n = sim
        .run(ctl.inquiry(
            &sim,
            &mut Link::new(&mut x, &mut data, |_, p| {
                if let Inbound::Acl { header, payload } = p {
                    assert_eq!(header.handle, h);
                    got.push((clock.now().as_nanos() - t0, payload[0], payload.len()));
                }
            }),
            4,
            0,
            &mut out,
        ))
        .unwrap();
    assert_eq!(n, 1);
    assert_eq!(got.len(), 16, "every packet delivered");
    for (i, &(at, first, len)) in got.iter().enumerate() {
        assert_eq!((first, len), (i as u8, 1000));
        // Within one poll interval of its arrival, long before the
        // inquiry's 5.12 s end.
        let due = (i as u64 + 1) * 100_000_000;
        assert!(at >= due && at < due + 1_000_000, "packet {i} at {at}");
    }
    assert_eq!(data.stats().acl_rx, 16);
}

/// The sync primitives: submit a command, send ACL data while it is
/// outstanding, and take the reply from the receive loop.
#[test]
fn primitives_interleave_commands_and_data() {
    let mut m = ModelConfig::dual_mode();
    m.acl_echo = true;
    let (sim, mut ctl, mut data, mut x) = up(m);
    let h = sim
        .run(ctl.create_connection(&sim, &mut Link::new(&mut x, &mut data, |_, _| {}), peer()))
        .unwrap()
        .handle;
    let mut buf = sim.alloc(64, 8);
    let hdr = AclHeader {
        handle: h,
        pb: ACL_START,
        bc: 0,
        dlen: 3,
    };
    buf.write_bytes(0, &hdr.to_bytes());
    buf.write_bytes(4, b"abc");
    buf.sync_for_device(0, 7);

    let cmd = ctl.submit(Opcode::READ_BD_ADDR, &[]).unwrap().unwrap();
    // A second command has to wait for the credit.
    assert_eq!(ctl.submit(Opcode::READ_LOCAL_VERSION, &[]), Ok(None));
    sim.run(x.send_command(&sim, cmd.bytes())).unwrap();
    // The command is outstanding; the data path is not blocked.
    data.send(
        &sim,
        &mut x,
        PacketType::Acl,
        h,
        Segment::new(buf.bus_addr(), 7),
        7,
    )
    .unwrap();
    assert_eq!(ctl.cmd_flow().outstanding(), Some(Opcode::READ_BD_ADDR));
    let (mut echoed, mut replies) = (0, 0);
    for _ in 0..100 {
        sim.advance(ms(1));
        while let Some(p) = Demux::new(&mut ctl, &mut data).poll(&sim, &mut x).unwrap() {
            if let Inbound::Acl { payload, .. } = p {
                assert_eq!(payload, b"abc");
                echoed += 1;
            }
        }
        if let Some(r) = ctl.take_reply() {
            assert_eq!(r.status, 0);
            assert_eq!(r.params.len(), 7);
            replies += 1;
        }
    }
    assert_eq!((echoed, replies), (1, 1));
    assert!(ctl.take_reply().is_none(), "a reply is taken once");
    assert_eq!(ctl.cmd_flow().outstanding(), None);
    assert!(ctl.cmd_flow().can_send());
    assert_eq!(x.take_sent().map(|(t, r)| (t, r.is_ok())), Some((7, true)));
}

/// Lifecycle transitions are reported as `hw` events.
#[test]
fn transitions_are_events() {
    let (sim, mut ctl, mut data, mut x) = up(ModelConfig::dual_mode());
    assert_eq!(ctl.state(), State::Up);
    sim.run(ctl.close(&sim, &mut Link::new(&mut x, &mut data, |_, _| {})))
        .unwrap();
    let ev = sim.events();
    let entered: Vec<_> = ev.iter().filter(|e| e.contains("->")).collect();
    assert_eq!(entered.len(), 3, "{ev:?}");
    assert!(entered[0].contains("Closed -> Open"));
    assert!(entered[1].contains("Open -> Up"));
    assert!(entered[2].contains("Up -> Closed"));
}

/// A transport that does nothing, for compile-time checks.
struct Nop;

impl Transport for Nop {
    async fn open<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
    ) -> Result<(), XportError> {
        Ok(())
    }
    async fn close<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
    ) -> Result<(), XportError> {
        Ok(())
    }
    async fn send_command<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: &[u8],
    ) -> Result<(), XportError> {
        Ok(())
    }
    fn send_data<H: hw::Barrier>(
        &mut self,
        _: &H,
        _: PacketType,
        _: Segment,
        _: u32,
    ) -> Result<(), XportError> {
        Ok(())
    }
    fn recv<H: hw::Barrier>(&mut self, _: &H) -> Result<Option<Packet<'_>>, XportError> {
        Ok(None)
    }
    fn take_sent(&mut self) -> Option<(u32, Result<(), XportError>)> {
        None
    }
}

/// The main control futures are `Send` over `NopHal`, and their sizes
/// (recorded in the README).
#[test]
fn control_futures_are_send() {
    type H = hw::NopHal<hw::ArrayMmio<1>, hw::dma::HostDma<[u8; 0]>>;
    let hal = H::new();
    let mut x = Nop;
    let mut data: Data<8> = Data::new();
    let mut ctl = Control::new(Config::LINUX);
    let mut link = Link::new(&mut x, &mut data, |_: Packet<'_>, _: Inbound<'_>| {});
    let up = ctl.up(&hal, &mut link);
    hw::testing::assert_send(&up);
    let up_size = core::mem::size_of_val(&up);
    drop(up);
    let cmd = ctl.command(&hal, &mut link, Opcode::RESET, &[]);
    hw::testing::assert_send(&cmd);
    let cmd_size = core::mem::size_of_val(&cmd);
    drop(cmd);
    let mut out = [InquiryResponse::default(); 1];
    let inq = ctl.inquiry(&hal, &mut link, 1, 0, &mut out);
    hw::testing::assert_send(&inq);
    let inq_size = core::mem::size_of_val(&inq);
    drop(inq);
    let conn = ctl.create_connection(&hal, &mut link, peer());
    hw::testing::assert_send(&conn);
    let conn_size = core::mem::size_of_val(&conn);
    drop(conn);
    std::println!(
        "up {up_size} command {cmd_size} inquiry {inq_size} create_connection {conn_size}"
    );
    assert!(up_size < 8192 && cmd_size < 2048);
}
