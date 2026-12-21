//! Configure Broadcom PatchRAM, open the HCI host and create a connection.
use bt_hci::{Control, Data, Link};
use hci_uart::{Config, Controller, NoWake, bcm::Options, command_only, wire::bcm::Hcd};
use hci_uart_model::{Model, ModelConfig, Profile};
use sim::{DMA_BASE, FlatRegs, Sim};
use uart::{Flow, Line};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut u = Model::new(ModelConfig::new(Profile::Broadcom));
    let peer = u.config().hci.peers[0].bdaddr;
    let line = Line::new(115_200, Flow::RtsCts);
    let mut rx = [0; 1028];
    let mut tx = [0; 1029];
    let mut host = Controller::new(&mut rx, &mut tx, Config::linux(line)).unwrap();
    let id = h.run(host.probe_bcm(&mut u, &h, None)).unwrap();
    // Synthetic command sequence accepted by the model.
    let image = Hcd::parse(&[
        0x4c, 0xfc, 5, 0, 0, 0, 0, 42, 0x4e, 0xfc, 4, 255, 255, 255, 255,
    ])
    .unwrap();
    let detected = h
        .run(host.load_bcm(&mut u, &h, Some(image), Options::linux(3_000_000)))
        .unwrap();
    let mut control = Control::new(bt_hci::Config::with_quirks(detected.quirks));
    let mut data = Data::<2>::new();
    let mut port = host.port(&mut u, &h, command_only, NoWake);
    let mut link = Link::new(&mut port, &mut data, |_, _| {});
    let acl_mtu = h.run(control.up(&h, &mut link)).unwrap().acl_mtu;
    let handle = h
        .run(control.create_connection(&h, &mut link, peer))
        .unwrap()
        .handle;
    println!(
        "chip {} at {} baud, ACL MTU {acl_mtu}, handle {handle}",
        id.chip, detected.line.baud
    );
    h.run(control.disconnect_user(&h, &mut link, handle))
        .unwrap();
    h.run(control.close(&h, &mut link)).unwrap();
    assert_eq!(u.serial.peer.errors, 0);
}
