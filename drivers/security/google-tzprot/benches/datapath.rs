//! Trusty media control packets.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_tzprot::Request;
fn bench(c: &mut Criterion) {
    c.bench_function("tzprot/encode", |b| {
        b.iter(|| {
            black_box(
                Request::Protection {
                    id: black_box(3),
                    enabled: true,
                }
                .encode(),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
