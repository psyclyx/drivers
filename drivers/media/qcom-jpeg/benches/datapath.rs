//! Program checks and command encoding.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_jpeg::{Block, Program};
fn bench(c: &mut Criterion) {
    let writes: Vec<[u32; 2]> = (0..200).map(|i| [0x200 + 4 * i, i]).collect();
    let mut out = vec![0; 402];
    c.bench_function("jpeg_program", |b| {
        b.iter(|| {
            let p = Program::new(Block::Encoder, black_box(&writes)).unwrap();
            p.commands(0x4_d000, &mut out)
        });
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
