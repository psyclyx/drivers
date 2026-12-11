//! The HCI core, the controller model and the simulator compiled to
//! WebAssembly: proof that nothing in the stack assumes an operating
//! system.
//!
//! ```text
//! cargo build -p pure-bt-hci-model --example bt_hci_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/bt_hci_wasm_demo.wasm
//! ```
//!
//! Brings a dual-mode controller up (`hci_init1..4`), runs an inquiry and
//! an LE scan, connects to the device it found, sends ACL data the remote
//! echoes back, and disconnects.

use core::time::Duration;

use pure_bt_hci::ctrl::{AdvSummary, Inbound};
use pure_bt_hci::wire::data::{ACL_START, AclHeader};
use pure_bt_hci::wire::event::InquiryResponse;
use pure_bt_hci::{Config, Controller, Host, PacketType};
use pure_bt_hci_model::{ModelConfig, ModelTransport};
use pure_hw::{DmaBuffer, Segment};

fn main() {
    let mut model = ModelConfig::dual_mode();
    model.acl_echo = true;
    let (sim, xport) = ModelTransport::world(model);
    let cfg = Config {
        host: Host::BLUETOOTHD,
        ..Config::LINUX
    };
    let mut hci: Controller<ModelTransport> = Controller::new(xport, cfg);
    let info = sim.run(hci.up(&sim)).expect("bring-up");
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
        .run(hci.inquiry(&sim, 2, 0, &mut found))
        .expect("inquiry");
    for r in &found[..n] {
        println!(
            "inquiry: {} class {:02x?} rssi {:?}",
            r.bdaddr, r.dev_class, r.rssi
        );
    }
    let mut seen = [AdvSummary::default(); 4];
    let m = sim
        .run(hci.le_scan(&sim, false, Duration::from_millis(300), &mut seen))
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
        .run(hci.create_connection(&sim, found[0].bdaddr))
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
    hci.send_data(
        &sim,
        PacketType::Acl,
        c.handle,
        Segment::new(buf.bus_addr(), 4 + msg.len() as u32),
        1,
    )
    .expect("send");
    sim.advance(Duration::from_millis(5));
    while let Some(p) = hci.poll(&sim).expect("poll") {
        if let Inbound::Acl { payload, .. } = p {
            println!("echo: {:?}", core::str::from_utf8(payload).unwrap_or("?"));
        }
    }
    let reason = sim
        .run(hci.disconnect_user(&sim, c.handle))
        .expect("disconnect");
    println!(
        "disconnected (reason {reason:#04x}); credits back: {}",
        hci.flow().acl.cnt
    );
}
