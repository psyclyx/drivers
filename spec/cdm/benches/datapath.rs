//! Encode and parse random-register updates.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use cdm::{Command, validate};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let pairs = core::array::from_fn::<_, 32, _>(|i| [4 * i as u32, 1_u32 << (i % 32)]);
    let mut dst = [0; 65];
    let command = Command::Random(&pairs);
    c.bench_function("cdm_32_writes", |b| {
        b.iter(|| black_box(command).encode(black_box(&mut dst)));
    });
    command.encode(&mut dst).unwrap();
    c.bench_function("cdm_validate_32", |b| b.iter(|| validate(black_box(&dst))));
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
