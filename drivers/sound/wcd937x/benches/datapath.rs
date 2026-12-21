//! Routing, detection and ramp decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use wcd937x::{
    Headphone, Headset, Mode, Playback,
    impedance::{Range, compensate},
};
fn bench(c: &mut Criterion) {
    let path = Playback {
        left: Some(Headphone {
            gain: 10,
            compander: true,
        }),
        right: Some(Headphone {
            gain: 10,
            compander: true,
        }),
        mode: Mode::HHiFi,
        ear: None,
        aux: false,
    };
    c.bench_function("signals", |b| b.iter(|| black_box(path).signals()));
    let detector = Headset::mechanical(true, true, [0; 8]);
    c.bench_function("classify", |b| {
        b.iter(|| black_box(detector).classify(black_box(850), black_box(1800)));
    });
    c.bench_function("zdet", |b| {
        b.iter(|| {
            Range::Medium
                .milliohms(black_box(0x8500))
                .unwrap()
                .map(|z| compensate(z, black_box(0x81)))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
