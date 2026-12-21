//! Measure vector admission and bounded address translation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_rmtfs::Window;
use qmi::rmtfs::Entry;
fn bench(c: &mut Criterion) {
    let window = Window::new(0x1000, 16 * 4096, true).unwrap();
    let vector = [Entry {
        sector: 0,
        address: 0x2000,
        count: 2,
    }; 16];
    c.bench_function("RMTFS translate 16 extents", |b| {
        b.iter(|| {
            let addresses = black_box(vector).map(|e| window.locate(e, 14 * 4096));
            black_box(addresses)
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
