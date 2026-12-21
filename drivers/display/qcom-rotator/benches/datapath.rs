//! Allocation planning, packing and dual-stream admission.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use blit::{Access, Pool, Storage};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, dma::HostDma};
use qcom_rotator::{
    Capabilities, Config, Format, Image, Interface, Job, Mode, Modifier, Pixel, Reservation,
};

fn benches(c: &mut Criterion) {
    let caps = Capabilities::detect(0x6000_0000, 0x1001_0000).unwrap();
    let cfg = Config::new(Mode::RegisterDma, Interface::new(4, 7));
    let source = Format::new(Pixel::Tp10, Modifier::Ubwc);
    let destination = Format::new(Pixel::Tp10, Modifier::Tiled);
    let mut job = Job::new(
        Image::new(source, 3840, 2160, Storage::one(0)),
        Image::new(destination, 1080, 1920, Storage::one(1)),
        60,
    );
    job.transform.rotate = true;
    c.bench_function("rotator/frame and metadata", |b| {
        b.iter(|| {
            let g = black_box(&job).check(caps, &cfg).unwrap();
            let src = black_box(source).packing(false).unwrap();
            let dst = black_box(destination).packing(true).unwrap();
            black_box((g, src, dst))
        });
    });
    c.bench_function("rotator/dual stream vote", |b| {
        let jobs = [job; 2];
        b.iter(|| black_box(Reservation::calculate(caps, &cfg, black_box(&jobs)).unwrap()));
    });
    let mapping = |base| HostDma::new(vec![0; 32 << 20], BusAddr(base));
    let mut pool = Pool::<_, 2, 16>::new(
        [mapping(0x0100_0000), mapping(0x0400_0000)],
        u64::from(u32::MAX),
    )
    .unwrap();
    let g = job.check(caps, &cfg).unwrap();
    c.bench_function("rotator/plane address validation", |b| {
        b.iter(|| {
            let mut plan = pool.plan(0).unwrap();
            let input = plan
                .image(job.source.storage, black_box(g.source), Access::Read)
                .unwrap();
            let output = plan
                .image(
                    job.destination.storage,
                    black_box(g.destination),
                    Access::Write,
                )
                .unwrap();
            black_box((input, output))
        });
    });
}
criterion_group!(group, benches);
criterion_main!(group);
