//! Deliver two services in reverse client order on a single channel.
use apr::{Header, service};
use hw::NopHal;
use ipc::Packet;
use qcom_apr::{AUDIO, Controller, Endpoint, Remote, Slot, VOICE};
use qcom_apr_model::Model;
fn main() {
    let mut storage = [0; 64];
    let mut queue = [Slot::new(&mut storage)];
    let mut clients = [
        Endpoint::new(&AUDIO, &mut []),
        Endpoint::new(&VOICE, &mut queue),
    ];
    let mut scratch = [0; 96];
    let mut c = Controller::new(Remote::Audio, &mut clients, &mut scratch).unwrap();
    let mut p = Model::default();
    c.start(&NopHal).unwrap();
    let mut bytes = [0; 64];
    for (index, request) in [
        (1, Header::adsp(service::MVM, 2, 0, 5, 21)),
        (0, Header::adsp(service::CORE, 0, 0, 7, 22)),
    ] {
        let len = request.encode(&mut bytes, &[]).unwrap();
        assert!(
            c.port(&NopHal, &mut p, index)
                .unwrap()
                .try_send(&bytes[..len])
                .unwrap()
        );
    }
    let mut audio = c.port(&NopHal, &mut p, 0).unwrap();
    assert_eq!(audio.try_recv(&mut bytes).unwrap(), None);
    let n = audio.try_recv(&mut bytes).unwrap().unwrap();
    assert_eq!(apr::Packet::parse(&bytes[..n]).unwrap().header.token, 7);
    let n = c.receive(1, &mut bytes).unwrap().unwrap();
    assert_eq!(apr::Packet::parse(&bytes[..n]).unwrap().header.token, 5);
    c.stop(&NopHal).unwrap();
    println!("Delivered the audio reply and preserved the voice reply");
}
