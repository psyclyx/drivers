//! Configure Broadcom PatchRAM, open the HCI host and create a connection.
//! Then set up a WCN786x on two wires, from its peripheral core on, and
//! stop it again.
use bt_hci::{Control, Data, Link, Transport};
use hci_uart::{
    Config, Controller, NoWake,
    bcm::Options,
    command_only,
    qca::{Board, Carried, Chip, Files, Image, Shared, Versions},
    wire::{
        bcm::Hcd,
        qca::{Baud, Nvm, Patch},
    },
};
use hci_uart_model::{Model, ModelConfig, Profile};
use sim::{DMA_BASE, FlatRegs, Sim};
use uart::{Flow, Line};
fn main() {
    broadcom();
    peach();
}
fn broadcom() {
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
fn peach() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut u = Model::new(ModelConfig::new(Profile::Peach));
    let mut rx = [0; 1028];
    let mut tx = [0; 1029];
    let line = Line::new(115_200, Flow::Ready);
    let mut host = Controller::new(&mut rx, &mut tx, Config::wcn786x(line)).unwrap();
    let chip = Chip::Wcn786x {
        carried: Carried::NONE,
        versions: Versions::Listed,
    };
    // Synthetic files: a streamed patch and an NVM with only the HCI tag.
    let mut patch = [0; 328];
    patch[..3].copy_from_slice(&[1, 0x44, 1]);
    patch[8..10].copy_from_slice(&[0x2c, 1]);
    patch[14] = 3;
    let mut nvm = [2, 15, 0, 0, 17, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    // One set serves both cores here. An ELF file with one empty segment
    // stands for the security core's.
    let mut elf = [0; 84];
    elf[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    (elf[28], elf[42], elf[44]) = (52, 32, 1);
    let baud = Baud::new(4_000_000).unwrap();
    let files = Files {
        patch: Patch::parse(&patch).unwrap(),
        nvm: Some(Nvm::prepare_wcn786x(&mut nvm, baud, true, None).unwrap()),
        boards: &[],
        board: Board::Read,
    };
    let shared = Shared {
        baud,
        files: Some(files),
        security: Some(Patch::parse(&elf).unwrap()),
    };
    h.run(host.probe_peripheral(&mut u, &h, chip)).unwrap();
    let cores = h.run(host.load_peripheral(&mut u, &h, shared)).unwrap();
    println!(
        "peripheral core {:?}, security core {:?}, firmware {:?}",
        cores.peripheral,
        cores.security,
        cores.label.unwrap()
    );
    let version = h.run(host.probe_wcn(&mut u, &h, chip)).unwrap();
    let up = h
        .run(host.load_wcn(&mut u, &h, Image::Files(files), None))
        .unwrap();
    println!(
        "SoC {:#x}, board {:?}, firmware {:?} at {} baud",
        version.soc,
        up.board,
        up.label.unwrap(),
        up.detected.line.baud
    );
    let mut port = host.port(&mut u, &h, command_only, NoWake);
    h.run(port.open(&h)).unwrap();
    h.run(port.shutdown(&h)).unwrap();
    assert!(!u.serial.peer.active);
    assert_eq!(u.serial.peer.errors, 0);
}
