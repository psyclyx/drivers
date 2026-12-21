//! Accelerator wire formats on the queue hot path.
#![allow(missing_docs, reason = "Criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gcip::{
    extra::Additional,
    kci::{Assignment, Request},
    ring::Ring,
    vii,
};
use hw::{BusAddr, Segment};

fn datapath(c: &mut Criterion) {
    let ring = Ring::new(341, Ring::TPU).unwrap();
    c.bench_function("GCIP non-power-of-two advance", |b| {
        b.iter(|| ring.advance(black_box(310), black_box(65)).unwrap());
    });
    let extra = Additional {
        inputs: &[1, 2, 3],
        outputs: &[4, 5],
        runtime: &[31; 270],
        ..Additional::default()
    };
    let mut out = [0; 512];
    c.bench_function("GCIP UCI supplementary object", |b| {
        b.iter(|| extra.write(black_box(&mut out)).unwrap());
    });
    let scratch = Segment::new(BusAddr(0x8000), 4096);
    let mut params = [0; 256];
    c.bench_function("GCIP KCI context allocation", |b| {
        b.iter(|| {
            Request::Allocate {
                client: black_box(77),
                slice: 10,
                first: true,
                assignment: Assignment::Dsp { cores: 3 },
            }
            .compile(scratch, black_box(&mut params))
            .unwrap()
            .encode(7)
            .unwrap()
        });
    });
    c.bench_function("GCIP VII encode", |b| {
        b.iter(|| {
            vii::Command {
                buffers: Some(black_box(scratch)),
                ..vii::Command::default()
            }
            .encode(1, 2)
            .unwrap()
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
