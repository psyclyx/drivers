//! One remote control key.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use ir_spi::{DUTY, Modulator};
fn bench(c: &mut Criterion) {
    let m = Modulator::new(5_000_000, 38_000, DUTY).unwrap();
    let pattern = ir_spi_model::nec(4, 8);
    let mut buffer = vec![0; m.size(&pattern).unwrap()];
    c.bench_function("ir_spi_nec_frame", |b| {
        b.iter(|| {
            m.encode(black_box(&pattern), &mut buffer)
                .unwrap()
                .bytes()
                .len()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
