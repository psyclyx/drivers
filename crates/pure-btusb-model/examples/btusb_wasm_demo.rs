//! The USB core, the Bluetooth USB transport, the HCI core and their
//! models compiled to WebAssembly.
//!
//! ```text
//! cargo build -p pure-btusb-model --example btusb_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/btusb_wasm_demo.wasm
//! ```
//!
//! Plugs a full-speed Bluetooth dongle into root port 1, enumerates and
//! configures it (`pure-usb`), binds it (`btusb_probe`), brings the
//! controller up over the control/interrupt endpoints (`hci_init1..4`)
//! and prints its address and version.

use pure_bt_hci::Controller;
use pure_bt_hci_model::ModelConfig;
use pure_btusb::BtUsb;
use pure_btusb::transport::{CMD_BUFFER, RX_BUFFER};
use pure_btusb_model::{UsbOptions, dongle};
use pure_usb::config::Configuration;
use pure_usb::enumerate::{self, Connect};
use pure_usb::hub::Hub;
use pure_usb_model::ModelHost;

fn main() {
    let (sim, mut host) = ModelHost::world(pure_usb_model::ModelConfig::default());
    host.with(|m, _| m.attach(1, dongle(ModelConfig::dual_mode(), UsbOptions::default())));
    let ucfg = pure_usb::Config::LINUX;
    let mut scratch = sim.alloc(4096, 64);
    let mut root = Hub::root(&host);
    sim.run(root.activate(&mut host, &sim, &ucfg, &mut scratch))
        .expect("activate");
    let ev = sim
        .run(root.port_event(&mut host, &sim, &ucfg, &mut scratch, 1, true))
        .expect("port event");
    let Connect::Device(mut dev) = sim
        .run(enumerate::port_connect(
            &mut root,
            &mut host,
            &sim,
            &ucfg,
            &mut scratch,
            1,
            ev.status,
            ev.change,
        ))
        .expect("connect")
    else {
        panic!("no device")
    };
    let config: Configuration<8, 16> = sim
        .run(enumerate::configure(
            &mut host,
            &sim,
            &ucfg,
            &mut dev,
            &mut scratch,
        ))
        .expect("configure");
    println!(
        "usb: {:04x}:{:04x} class {:02x}/{:02x}/{:02x}, {} interface altsettings",
        dev.descriptor.vendor_id,
        dev.descriptor.product_id,
        dev.descriptor.class,
        dev.descriptor.sub_class,
        dev.descriptor.protocol,
        config.interfaces().len()
    );
    let bcfg = pure_btusb::Config::LINUX;
    let (layout, binding) = sim
        .run(pure_btusb::probe(
            &mut host,
            &sim,
            &bcfg,
            &dev,
            &config,
            &mut scratch,
        ))
        .expect("probe");
    println!(
        "btusb: interface {} intr {:#04x} bulk {:#04x}/{:#04x} sco {:?} quirks {:?}",
        layout.ifnum,
        layout.intr_in.address,
        layout.bulk_in.address,
        layout.bulk_out.address,
        layout.isoc_ifnum,
        binding.quirks
    );
    let x = BtUsb::new(
        host,
        dev,
        layout,
        binding,
        sim.alloc(RX_BUFFER, 64),
        sim.alloc(CMD_BUFFER, 64),
        bcfg,
    )
    .expect("transport");
    let mut hci = Controller::<_>::new(x, pure_bt_hci::Config::with_quirks(binding.quirks));
    sim.run(hci.open(&sim)).expect("open");
    sim.run(pure_btusb::setup::run(
        &mut hci,
        &sim,
        binding.setup,
        dev.descriptor.device_version,
    ))
    .expect("setup");
    let info = sim.run(hci.init(&sim)).expect("init");
    println!(
        "hci0: BD_ADDR {} HCI ver {} rev {:#06x} LMP subver {:#06x} manufacturer {}",
        info.bdaddr,
        info.version.hci_ver,
        info.version.hci_rev,
        info.version.lmp_subver,
        info.version.manufacturer
    );
    let s = hci.transport().stats();
    println!(
        "btusb: {} commands, {} events, {} bytes received",
        s.cmd_tx, s.evt_rx, s.byte_rx
    );
}
