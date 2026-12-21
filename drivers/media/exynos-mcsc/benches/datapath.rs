//! Geometry and command-construction cost with all five writeback engines.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use blit::{Rect, Storage};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_mcsc::{Format, Input, Job, Output, Pixel, Scale, Yuv};
fn bench(c: &mut Criterion) {
    let buffers: [[Storage; 8]; 5] =
        core::array::from_fn(|i| core::array::from_fn(|n| Storage::one((8 * i + n) as u8)));
    let crop = Rect::from_size(4096, 2160);
    let outputs: [Output; 5] = core::array::from_fn(|i| {
        Output::new(
            i as u8,
            crop,
            640,
            360,
            Format::new(Pixel::Yuv(Yuv::Nv12)),
            &buffers[i],
        )
    });
    let job = Job {
        id: 17,
        input: Input::new(4096, 2160),
        outputs: &outputs,
    };
    c.bench_function("mcsc_post_scaler", |b| {
        b.iter(|| black_box(Scale::new([4096, 2160], black_box(crop), 0, [640, 360]).unwrap()));
    });
    c.bench_function("mcsc_five_ports_eight_slots", |b| {
        b.iter(|| black_box(black_box(job).loader_bytes().unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
