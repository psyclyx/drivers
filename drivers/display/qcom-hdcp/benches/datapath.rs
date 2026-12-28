//! Length check of a stream list.
#![allow(missing_docs)] // Criterion generates a public function.
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use qcom_hdcp::Message;
fn bench(c: &mut Criterion) {
    let body = [0, 0, 1, 0, 1, 0, 0];
    c.bench_function("hdcp_length", |b| {
        b.iter(|| black_box(Message::Streams).length(black_box(&body)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
