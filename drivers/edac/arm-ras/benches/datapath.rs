//! Selected record decoding and IRQ routing.
#![allow(missing_docs)]
use arm_ras::{Config, Kryo, regs::Status, routes::Route, wire::decode};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let cfg = Config::Kryo {
        cpu: Kryo::Silver,
        shared: false,
    };
    c.bench_function("arm-ras/decode", |b| {
        b.iter(|| {
            decode(
                cfg,
                0,
                black_box(Status(0x4000_0007)),
                black_box(0xf000_0002),
            )
        });
    });
    let route = Route {
        irq: 32,
        eligible: 0xff00,
        enable: false,
    };
    c.bench_function("arm-ras/target", |b| {
        b.iter(|| black_box(route).target(black_box(Some(0))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
