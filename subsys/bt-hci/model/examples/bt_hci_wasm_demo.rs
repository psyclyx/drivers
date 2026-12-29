//! The HCI core, the controller model and the simulator compiled to
//! WebAssembly: proof that nothing in the stack assumes an operating
//! system.
//!
//! ```text
//! cargo build -p halos-bt-hci-model --example bt_hci_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/bt_hci_wasm_demo.wasm
//! ```
//!
//! Brings a dual-mode controller up (`hci_init1..4`), runs an inquiry and
//! an LE scan, connects to the device it found, sends ACL data the remote
//! echoes back, and disconnects. The three values the core splits into
//! are spelled out: [`Control`] (the command channel), [`Data`] (credits
//! and connections) and the transport, joined by a [`Link`] while a
//! control-path wait runs and by [`Demux`] in the receive loop.

use core::time::Duration;

use bt_hci::wire::data::{ACL_START, AclHeader};
use bt_hci::wire::event::InquiryResponse;
use bt_hci::{
    AdvSummary, Config, Control, Data, Demux, Host, Inbound, Link, Packet, PacketType, Transport,
};
use bt_hci_model::{ModelConfig, ModelTransport};
use hw::{DmaBuffer, Segment};

/// What the demo does with packets a control-path wait passes on.
fn show(_: Packet<'_>, p: Inbound<'_>) {
    if let Inbound::Acl { header, payload } = p {
        println!(
            "data during a wait: handle {:#x}, {} bytes",
            header.handle,
            payload.len()
        );
    }
}

fn main() {
    let mut model = ModelConfig::dual_mode();
    model.acl_echo = true;
    let (sim, mut xport) = ModelTransport::world(model);
    let cfg = Config {
        host: Host::BLUETOOTHD,
        ..Config::LINUX
    };
    let mut ctl = Control::new(cfg);
    let mut data: Data<8> = Data::new();
    let info = sim
        .run(ctl.up(&sim, &mut Link::new(&mut xport, &mut data, show)))
        .expect("bring-up")
        .clone();
    println!(
        "hci0: {} HCI {} rev {:#06x}, manufacturer {}, ACL {}x{}, LE {}x{}",
        info.bdaddr,
        info.version.hci_ver,
        info.version.hci_rev,
        info.version.manufacturer,
        info.acl_pkts,
        info.acl_mtu,
        info.le_pkts,
        info.le_mtu
    );
    let mut found = [InquiryResponse::default(); 4];
    let n = sim
        .run(ctl.inquiry(
            &sim,
            &mut Link::new(&mut xport, &mut data, show),
            2,
            0,
            &mut found,
        ))
        .expect("inquiry");
    for r in &found[..n] {
        println!(
            "inquiry: {} class {:02x?} rssi {:?}",
            r.bdaddr, r.dev_class, r.rssi
        );
    }
    let mut seen = [AdvSummary::default(); 4];
    let m = sim
        .run(ctl.le_scan(
            &sim,
            &mut Link::new(&mut xport, &mut data, show),
            false,
            Duration::from_millis(300),
            &mut seen,
        ))
        .expect("scan");
    for a in &seen[..m] {
        println!(
            "le: {} type {} rssi {} data {:02x?}",
            a.addr,
            a.addr_type,
            a.rssi,
            a.data()
        );
    }
    let c = sim
        .run(ctl.create_connection(
            &sim,
            &mut Link::new(&mut xport, &mut data, show),
            found[0].bdaddr,
        ))
        .expect("connect");
    println!("connected to {} handle {:#x}", c.bdaddr, c.handle);
    let mut buf = sim.alloc(64, 64);
    let msg = b"hello, controller";
    buf.write_bytes(
        0,
        &AclHeader {
            handle: c.handle,
            pb: ACL_START,
            bc: 0,
            dlen: msg.len() as u16,
        }
        .to_bytes(),
    );
    buf.write_bytes(4, msg);
    buf.sync_for_device(0, 4 + msg.len());
    data.send(
        &sim,
        &mut xport,
        PacketType::Acl,
        c.handle,
        Segment::new(buf.bus_addr(), 4 + msg.len() as u32),
        1,
    )
    .expect("send");
    sim.advance(Duration::from_millis(5));
    // The data-path receive loop: transport -> Demux -> caller.
    while let Some(p) = Demux::new(&mut ctl, &mut data)
        .poll(&sim, &mut xport)
        .expect("poll")
    {
        if let Inbound::Acl { payload, .. } = p {
            println!("echo: {:?}", core::str::from_utf8(payload).unwrap_or("?"));
        }
    }
    while xport.take_sent().is_some() {}
    let reason = sim
        .run(ctl.disconnect_user(&sim, &mut Link::new(&mut xport, &mut data, show), c.handle))
        .expect("disconnect");
    println!(
        "disconnected (reason {reason:#04x}); credits back: {}",
        data.flow().acl.cnt
    );
}
