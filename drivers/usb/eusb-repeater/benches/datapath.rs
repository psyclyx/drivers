//! Register merge and validation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use eusb_repeater::{Tune, regs};
fn bench(c: &mut Criterion) {
    let t = Tune {
        reg: regs::E_TX_ADJUST_PORT1,
        shift: 3,
        mask: 3,
        value: 1,
    };
    c.bench_function("tune", |b| b.iter(|| black_box(t).apply(black_box(0xc0))));
}
criterion_group!(benches, bench);
criterion_main!(benches);
