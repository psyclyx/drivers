//! Command and window checks.
#![allow(missing_docs)] // Criterion generates a public function.
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use dp_aux::{Data, Message, Window};
fn bench(c: &mut Criterion) {
    c.bench_function("aux_dpcd_range", |b| {
        b.iter(|| {
            Window::linear(black_box(0x6900b))
                .validate(black_box(522))
                .unwrap();
        });
    });
    let data = [1; 16];
    c.bench_function("aux_request", |b| {
        b.iter(|| {
            Message::new(black_box(0x120), Data::Write(black_box(&data)))
                .unwrap()
                .request()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
