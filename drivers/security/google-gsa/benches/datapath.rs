//! Mail command framing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_gsa::wire;
fn bench(c: &mut Criterion) {
    c.bench_function("gsa_load_request", |b| {
        b.iter(|| wire::request(90, black_box(&wire::image(0x1234_5678, 0x1234_5678_9000))));
    });
    let response = [wire::NOS | wire::RESPONSE, 0, 2, 0, 32];
    c.bench_function("gsa_reply", |b| {
        b.iter(|| wire::reply(wire::NOS, black_box(&response)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
