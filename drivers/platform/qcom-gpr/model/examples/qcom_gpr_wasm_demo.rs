//! Deliver two clients in reverse order on a single channel.
use gpr::{Header, service};
use hw::NopHal;
use ipc::Packet;
use qcom_gpr::{AUDIO, Controller, Endpoint, Remote, Slot, USER};
use qcom_gpr_model::Model;
fn main() {
    let mut storage = [0; 64];
    let mut queue = [Slot::new(&mut storage)];
    let mut clients = [
        Endpoint::new(&AUDIO, &mut []),
        Endpoint::new(&USER, &mut queue),
    ];
    let mut scratch = [0; 96];
    let mut c = Controller::new(Remote::Audio, &mut clients, &mut scratch).unwrap();
    let mut p = Model::default();
    c.start(&NopHal).unwrap();
    let mut bytes = [0; 64];
    for (index, request) in [
        (1, Header::adsp(0x2001, 0x6001, 5, 0x0100_1006)),
        (0, Header::adsp(service::CORE, 1, 7, 0x0100_1021)),
    ] {
        let len = request.encode(&mut bytes, &[]).unwrap();
        let mut port = c.port(&NopHal, &mut p, index).unwrap();
        assert!(port.try_send(&bytes[..len]).unwrap());
    }
    let mut audio = c.port(&NopHal, &mut p, 0).unwrap();
    assert_eq!(audio.try_recv(&mut bytes).unwrap(), None);
    let n = audio.try_recv(&mut bytes).unwrap().unwrap();
    assert_eq!(gpr::Packet::parse(&bytes[..n]).unwrap().header.token, 7);
    let n = c.receive(1, &mut bytes).unwrap().unwrap();
    assert_eq!(gpr::Packet::parse(&bytes[..n]).unwrap().header.token, 5);
    c.stop(&NopHal).unwrap();
    println!("Delivered the kernel reply and preserved the user reply");
}
