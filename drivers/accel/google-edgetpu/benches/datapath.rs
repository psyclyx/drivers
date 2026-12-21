//! Firmware telemetry and external queue planning.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gcip::image::Region;
use google_edgetpu::wire::{PeerProfile, Queue};

fn datapath(c: &mut Criterion) {
    let mut raw = [0; gcip::image::CONFIG];
    raw[0..4].copy_from_slice(&4096u32.to_le_bytes());
    raw[4..8].copy_from_slice(&4096u32.to_le_bytes());
    raw[8..12].copy_from_slice(&4096u32.to_le_bytes());
    let image = gcip::image::Config::parse(raw).unwrap();
    c.bench_function("google-edgetpu/telemetry", |b| {
        b.iter(|| {
            google_edgetpu::wire::Layout::parse(black_box(&image), 4096)
                .unwrap()
                .rings(1)
                .unwrap()
        });
    });
    let cfg = PeerProfile {
        command: Queue {
            bytes: 3072,
            stride: 48,
        },
        response: Queue {
            bytes: 1536,
            stride: 24,
        },
        priority: 0,
        automatic: true,
    };
    let command = Region::new(0x1000, 4096).unwrap();
    let response = Region::new(0x2000, 4096).unwrap();
    c.bench_function("google-edgetpu/peer queues", |b| {
        b.iter(|| cfg.bind(black_box(command), black_box(response)).unwrap());
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
