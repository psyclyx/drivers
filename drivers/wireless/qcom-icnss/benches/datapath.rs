//! Registration parsing and verified shared-memory range checks.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_icnss::{Msa, Permissions, Profile};
use qmi::wlfw::{Region, Request};
fn bench(c: &mut Criterion) {
    let msa = Msa {
        base: 0x100_0000,
        size: 0x100_000,
        permissions: Permissions::Assign(4096),
    };
    let region = Region {
        address: msa.base,
        size: 0x2_0000,
        secure: false,
    };
    let request = Request::Register(Profile::ICNSS.registration);
    let mut bytes = [0; 96];
    let n = request.write(&mut bytes, 1).unwrap();
    c.bench_function("ICNSS region", |b| {
        b.iter(|| black_box(msa).contains(black_box(region)));
    });
    c.bench_function("WLFW registration", |b| {
        b.iter(|| Request::parse(qmi::Message::parse(black_box(&bytes[..n])).unwrap()).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
