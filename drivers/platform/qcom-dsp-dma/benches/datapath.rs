//! Validate the complete DSP-visible range.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_dsp_dma::Window;
fn bench(c: &mut Criterion) {
    let window = Window::audio(4096, 1 << 28, 0x23, 0xf).unwrap();
    c.bench_function("qcom-dsp-dma/address", |b| {
        b.iter(|| black_box(window).address(black_box(8192), black_box(4096)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
