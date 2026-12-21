//! Client command preparation and shared firmware descriptors.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gcip::uci::Power;
use gcip_runtime::{Access, Grant};
use google_gxp::{Work, wire::Shared};
use google_gxp_model::fixture::Files;
use hw::{BusAddr, Segment};

fn datapath(c: &mut Criterion) {
    let files = Files::new(3);
    let images = files.parse().unwrap();
    c.bench_function("google-gxp/shared config", |b| {
        b.iter(|| Shared::parse(black_box(images.core_config())).unwrap());
    });
    let logs = core::array::from_fn(|i| {
        Some(
            Grant::new(
                0x1000 + i as u64 * 8192,
                0x1_0000_0000 + i as u64 * 8192,
                8192,
                Access::ReadWrite,
            )
            .unwrap(),
        )
    });
    c.bench_function("google-gxp/log descriptor", |b| {
        b.iter(|| Shared::descriptor(black_box(&logs), None).unwrap());
    });
    let segment = Segment::new(BusAddr(0x10000), 64);
    c.bench_function("google-gxp/core command", |b| {
        b.iter(|| Work::core(black_box(segment), 2, Power { dsp: 2, memory: 3 }).unwrap());
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
