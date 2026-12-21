//! AoC endpoint encoding and producer accounting.
#![allow(missing_docs)]
use aoc_audio::{
    Buffer, Direction, Format, Sample,
    data::remote,
    wire::{Entrypoint, Mode},
};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use ipc::Occupancy;
fn bench(c: &mut Criterion) {
    let e = Entrypoint {
        channel: 0,
        mode: Mode::Playback,
        format: Format {
            channels: 2,
            rate_hz: 48_000,
            sample: Sample::I16,
        },
        watermark: 48_000,
        buffer: Buffer {
            bytes: 4096,
            period: 1024,
        },
    };
    c.bench_function("aoc_audio_descriptor", |b| {
        b.iter(|| black_box(e).descriptor().unwrap());
    });
    c.bench_function("aoc_audio_progress", |b| {
        b.iter(|| {
            remote(
                Direction::Playback,
                black_box(123_456),
                4096,
                black_box(Occupancy {
                    readable: 0,
                    writable: 1234,
                    lost: 0,
                }),
            )
            .unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
