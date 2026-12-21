//! Two independently bound IBSS interfaces exchange one QoS packet.
use sim::{DMA_BASE, FlatRegs, Sim};
use wlan::{Channel, Definition, Width};
use wondertap::{
    Config, Controller, Features, Fixed, Fragment, Guard, Preamble, Profile, Receiver,
};
use wondertap_model::Model;
fn profile(id: u8) -> Profile {
    Profile {
        mac: eth::MacAddr([2, 0, 0, 0, 0, id]),
        bssid: eth::MacAddr([2, 1, 2, 3, 4, 5]),
        country: *b"ZZ",
        channel: Definition::single(Channel::from_mhz(5180).unwrap()).unwrap(),
        rate: Fixed {
            preamble: Preamble::He,
            width: Width::Mhz20,
            guard: Guard::Auto,
            streams: 1,
            mcs: 1,
        },
        features: Features::AMSDU | Features::RATE_ADAPTATION,
    }
}
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut a = Controller::new(Config::linux(profile(1))).unwrap();
    let mut b = Controller::new(Config::linux(profile(2))).unwrap();
    let (mut radio_a, mut radio_b) = (Model::default(), Model::default());
    s.run(a.start(&mut radio_a, &s)).unwrap();
    s.run(b.start(&mut radio_b, &s)).unwrap();
    let tx = a.transmit(profile(2).mac, 3, b"hello", false).unwrap();
    let packet = radio_a.on_air(&tx, 9001, -37).unwrap();
    let mut rx = Receiver::new(&mut []);
    let got = rx
        .push(&b, b.binding().unwrap(), Fragment::Single, &packet)
        .unwrap()
        .unwrap();
    assert_eq!(got.packet().frame.payload(), b"hello");
    println!(
        "QoS data from {} at {:?} dBm",
        got.source(),
        got.packet().status.signal
    );
    s.run(a.stop(&mut radio_a, &s)).unwrap();
    s.run(b.stop(&mut radio_b, &s)).unwrap();
}
