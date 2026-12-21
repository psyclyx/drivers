//! CPU monitor readback and masked updates.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_core_hang::{Settings, regs::Control};
fn bench(c: &mut Criterion) {
    c.bench_function("readback", |b| {
        b.iter(|| Settings::decode(black_box(Control(0x5555_55b2)), black_box(2048)));
    });
    let target = Settings {
        threshold: 2048,
        event: 7,
        enabled: true,
    };
    c.bench_function("merge", |b| {
        b.iter(|| black_box(target).encode(black_box(Control(0x5aaa_5500))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
