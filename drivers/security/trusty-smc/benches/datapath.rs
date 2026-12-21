//! Secure monitor call frames and log cursor wrap.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use trusty::Request;
use trusty_smc::{shared::Cursor, wire::Call};
fn bench(c: &mut Criterion) {
    c.bench_function("trusty/kick", |b| {
        b.iter(|| {
            black_box(
                Call::request(black_box(5), Request::kick(black_box(3), black_box(8))).frame(),
            )
        });
    });
    c.bench_function("trusty/overrun", |b| {
        b.iter(|| black_box(Cursor { get: black_box(64) }.overrun(black_box(128), 4096)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
