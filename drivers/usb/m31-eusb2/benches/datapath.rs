//! Masked update and board write check. The PHY has no data path.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use m31_eusb2::{Reference, Write};

fn bench(c: &mut Criterion) {
    let step = Reference::Mhz38_4.step();
    c.bench_function("step", |b| b.iter(|| step.apply(black_box(0x5))));
    c.bench_function("board_write", |b| {
        b.iter(|| Write::new(0, black_box(0x16c)).valid());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
