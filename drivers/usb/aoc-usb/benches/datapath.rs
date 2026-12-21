//! Ring and device notification packet construction.
#![allow(missing_docs)]
use aoc_usb::{Device, Direction, Ring, wire::Command};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::BusAddr;
fn bench(c: &mut Criterion) {
    let device = Device {
        bus: 1,
        number: 2,
        slot: 1,
    };
    let ring = Ring {
        first: BusAddr(0x4000),
        segments: 1,
        per_segment: 256,
        max_packet: 192,
        cycle: true,
        free: 254,
    };
    let mut bytes = [0; 44];
    c.bench_function("connection", |b| {
        b.iter(|| {
            Command::Connection(Some(black_box(device)), true)
                .encode(0, black_box(&mut bytes))
                .unwrap()
        });
    });
    c.bench_function("isoch", |b| {
        b.iter(|| {
            Command::Isoch(Direction::Playback, black_box(ring))
                .encode(0, black_box(&mut bytes))
                .unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
