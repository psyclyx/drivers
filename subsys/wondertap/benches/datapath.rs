//! QoS submission, classification and frame checks.
#![allow(missing_docs)] // Criterion-generated entry.
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use sim::{DMA_BASE, FlatRegs, Sim};
use wlan::{Channel, Definition, Width};
use wondertap::{
    Config, Controller, Features, Fixed, Fragment, Guard, Preamble, Profile, Receiver,
};
use wondertap_model::Model;
fn bench(c: &mut Criterion) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut radio = Model::default();
    let profile = Profile {
        mac: eth::MacAddr([2, 0, 0, 0, 0, 1]),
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
        features: Features::AMSDU,
    };
    let mut tx = Controller::new(Config::linux(profile)).unwrap();
    s.run(tx.start(&mut radio, &s)).unwrap();
    let peer = eth::MacAddr([2, 0, 0, 0, 0, 2]);
    let payload = [0x55; 1460];
    c.bench_function("wondertap_tx", |b| {
        b.iter(|| tx.transmit(peer, black_box(1), &payload, false).unwrap());
    });
    let out = tx.transmit(peer, 1, &payload, false).unwrap();
    let bytes = radio.on_air(&out, 100, -24).unwrap();
    let mut rx = Receiver::new(&mut []);
    let mut other = Controller::new(Config::linux(Profile {
        mac: peer,
        ..profile
    }))
    .unwrap();
    s.run(other.start(&mut Model::default(), &s)).unwrap();
    c.bench_function("wondertap_rx_fcs", |b| {
        b.iter(|| {
            let frame = rx
                .push(
                    &other,
                    other.binding().unwrap(),
                    Fragment::Single,
                    black_box(&bytes),
                )
                .unwrap()
                .unwrap();
            black_box(frame.packet().status);
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
