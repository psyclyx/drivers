//! Frame words and submit.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::Raw;
use qcom_tfe1080::{Config, Image, Port, Samples, Variant, wire::frame_words};
fn bench(c: &mut Criterion) {
    let image = Image::Lines {
        width: 4096,
        height: 3072,
        samples: Samples::Packed(Raw::Bits10),
        stride: None,
    };
    let cfg = Config::new(Variant::Full, 4)
        .output(Port::Rdi0, image)
        .output(Port::Rdi1, image)
        .output(Port::ExposureGrid, Image::Blob { bytes: 0x2_0000 });
    c.bench_function("tfe1080_layout", |b| b.iter(|| black_box(&cfg).layout()));
    let layout = cfg.layout().unwrap();
    let plane = layout.plane(Port::Rdi0).unwrap();
    c.bench_function("tfe1080_frame_words", |b| {
        b.iter(|| frame_words(Variant::Full, black_box(plane), black_box(0x8_1234_5600)));
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
