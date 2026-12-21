//! SoundWire transfer and port encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use soundwire::{Address, Bank, Endpoint, Port, Timing};
fn bench(c: &mut Criterion) {
    let ep = Endpoint {
        port: Port::new(1).unwrap(),
        channels: 3,
        timing: Timing {
            full: true,
            word: Some(16),
            ..Timing::new(400, 1)
        },
    };
    c.bench_function("soundwire_page", |b| {
        b.iter(|| Address::new(black_box(0x17f_122a), true).unwrap());
    });
    c.bench_function("soundwire_port", |b| {
        b.iter(|| {
            for w in black_box(ep).writes(Bank::One, true) {
                black_box(w);
            }
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
