//! CPU-side validation, placement-free loader planning and crop math.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use blit::Address;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_be::{
    Block, Image, Input, Job, Output, Packing, Sensor, Size, Stage,
    mcfp::{self, Distribution, Mode, Motion},
};

fn bench(c: &mut Criterion) {
    let size = Size::new(4096, 3072).unwrap();
    let sensor = Sensor::native(size);
    c.bench_function("rgbp_sensor_projection", |b| {
        b.iter(|| {
            black_box(
                black_box(sensor)
                    .radial(Block::Rgbp, black_box(size))
                    .unwrap(),
            )
        });
    });
    let image = |i| Image::new(i, Packing::Packed10);
    let frame = mcfp::Frame {
        output: Output::Both(image(1)),
        motion: Some(Motion {
            at: Address::base(2),
            x: 0,
            y: 0,
        }),
        drc: Some(Distribution {
            current: Address::base(3),
            previous: Address::base(4),
        }),
        saturation: Some(Address::base(5)),
        mode: Mode::Normal {
            previous: image(6),
            weights: Address::base(7),
            update: Some(Address::base(8)),
        },
        ..mcfp::Frame::new(size, Input::Memory(image(0)))
    };
    let job = Job::new(7, Stage::Mcfp(&frame));
    c.bench_function("mcfp_fourteen_channels", |b| {
        b.iter(|| black_box(black_box(job).loader_bytes().unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
