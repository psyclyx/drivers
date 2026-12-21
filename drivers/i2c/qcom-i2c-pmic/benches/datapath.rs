//! QPNP page address and interrupt programming.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_i2c_pmic::{Trigger, wire};
fn bench(c: &mut Criterion) {
    c.bench_function("write frame", |b| {
        b.iter(|| {
            let mut out = [0; 10];
            let frame = wire::write_frame(
                &mut out,
                black_box(0x0900),
                black_box(&[1, 2, 3, 4, 5, 6, 7, 8]),
            )
            .unwrap();
            black_box(frame);
        });
    });
    c.bench_function("irq configure", |b| {
        b.iter(|| {
            spmi::irq::sense(
                black_box([0xff, 0x50, 0x35]),
                black_box(6),
                black_box(Trigger::Falling),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
