//! Baseline JPEG marker and block throughput.
#![allow(missing_docs, reason = "Criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use jpeg::{Frame, Sampling, Tables, encode, parse};

fn datapath(c: &mut Criterion) {
    let tables = Tables::quality(92).unwrap();
    let frame = Frame::new(128, 96, Sampling::Y420);
    let mut dst = [0u8; 16384];
    let generate = |dst: &mut [u8]| {
        encode(frame, &tables, dst, |b, _, coeff| {
            coeff[0] = (b.x / 4).cast_signed();
            coeff[3] = -7;
            Ok(())
        })
        .unwrap()
    };
    let n = generate(&mut dst);
    let mut t = Tables::new();
    c.bench_function("jpeg parse header", |b| {
        b.iter(|| parse(black_box(&dst[..n]), &mut t).unwrap());
    });
    let h = parse(&dst[..n], &mut t).unwrap();
    c.bench_function("jpeg decode coefficients", |b| {
        b.iter(|| {
            h.decode(black_box(&dst[..n]), &t, |_, _, k| {
                black_box(k);
                Ok(())
            })
            .unwrap()
        });
    });
    c.bench_function("jpeg encode coefficients", |b| {
        b.iter(|| generate(black_box(&mut dst)));
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
