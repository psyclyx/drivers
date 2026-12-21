//! NAL queue and scratch-layout microbenchmarks.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_mfc::{
    Decoded, Encoded, Format, Minimum, Options, Pixel, Surface, Workspace, nal::Entry,
};
use video::{Codec, Direction, Mode, Size};

fn datapath(c: &mut Criterion) {
    let in_packet = Entry::new(true, 0, 7);
    let dec = in_packet.bytes();
    let enc = Entry::new(false, 2, 3).bytes();
    c.bench_function("mfc_nal_publish", |b| {
        b.iter(|| black_box(&in_packet).bytes());
    });
    c.bench_function("mfc_nal_decode_reply", |b| {
        b.iter(|| Decoded::queued(&Entry::read(black_box(&dec), 0).unwrap()));
    });
    c.bench_function("mfc_nal_encode_reply", |b| {
        b.iter(|| Encoded::queued(&Entry::read(black_box(&enc), 0).unwrap()));
    });
    let size = Size::new(3840, 2160).unwrap();
    let fmt = Format::new(Pixel::P010, 64);
    let mut seq = exynos_mfc_model::sequence(size);
    seq.chroma_bits = 10;
    seq.luma_bits = 10;
    seq.pictures = 8;
    seq.vectors = 8;
    let surface = Surface::new(size, fmt, Direction::Decode, Minimum::default()).unwrap();
    c.bench_function("mfc_uhd_hevc_layout", |b| {
        b.iter(|| {
            Workspace::new(
                Mode::decoder(Codec::Hevc),
                black_box(seq),
                surface,
                Options::default(),
            )
            .unwrap()
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
