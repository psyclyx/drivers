//! Extract an unaligned fuse field.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_qfprom::holi;
fn bench(c: &mut Criterion) {
    c.bench_function("QFPROM ADSP variant", |b| {
        b.iter(|| holi::ADSP_VARIANT.extract(black_box(&[0xc0, 0x02])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
