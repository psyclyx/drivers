//! RPM request packing and response dispatch.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_rpm::{Ack, Version, wire};
use rpm::{Resource, Set, Vote};
fn bench(c: &mut Criterion) {
    let mut data = [0; 128];
    let r = Resource::new(*b"busa", 2);
    let vote = [Vote::word(0x007a_484b, 19200)];
    c.bench_function("rpm/encode", |b| {
        b.iter(|| {
            wire::encode(
                Version::V0,
                7,
                Set::Active,
                r,
                black_box(&vote),
                black_box(&mut data),
            )
        });
    });
    let frame = qcom_rpm_model::reply(Version::V1, 10, None);
    c.bench_function("rpm/ack", |b| {
        b.iter(|| Ack::decode(Version::V1, black_box(&frame)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
