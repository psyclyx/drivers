//! Property batching, resource selection and allocation planning.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, Segment};
use qcom_vidc::{Demand, Memory, Metadata, Pixel, Policy, Setup};
use vidc_hfi::{Command, Requirements};
use video::{Arena, Codec, Rate, Size};
fn datapath(c: &mut Criterion) {
    let size = Size {
        width: 1920,
        height: 1080,
    };
    let rate = Rate::new(30000, 1001).unwrap();
    let mut dec = Setup::decoder(Codec::Hevc, size, Pixel::P010, rate);
    dec.metadata = Metadata::HDR | Metadata::DISPLAY | Metadata::TIMESTAMP;
    let mut enc = Setup::encoder(Codec::Hevc, size, Pixel::Tp10Ubwc, rate, 8_000_000);
    enc.metadata = Metadata::ROI | Metadata::HDR10_PLUS;
    let req = [
        [4, 0x1_0000, 0, 1, 1, 1, 0, 4096],
        [5, 0x8000, 0, 1, 1, 1, 0, 4096],
        [6, 0x100_0000, 0, 1, 1, 1, 0, 4096],
        [7, 0x2_0000, 0, 4, 4, 4, 0, 8192],
        [2, 0x40_0000, 0, 8, 8, 8, 0, 4096],
        [3, 0x50_0000, 0, 4, 4, 4, 0, 4096],
    ];
    let arena = Arena::new(Segment::new(BusAddr(0x1000_0000), 128 << 20)).unwrap();
    c.bench_function("vidc/decoder private memory", |b| {
        b.iter(|| {
            let requests = Requirements::parse(black_box(req.as_flattened())).unwrap();
            black_box(Memory::plan(black_box(dec), arena, requests, 16, false, None, 8).unwrap())
        });
    });
    c.bench_function("vidc/encoder property packets", |b| {
        let mut scratch = [0; 256];
        b.iter(|| {
            black_box(enc)
                .properties(false, |key, value| {
                    let words = Command::Set { sid: 1, key, value }
                        .write(&mut scratch)
                        .unwrap()
                        .words();
                    black_box(words);
                    Ok(())
                })
                .unwrap();
        });
    });
    let policy = Policy {
        rates: &[96_000_000, 180_000_000, 300_000_000, 400_000_000],
        peak: 4_000_000_000,
    };
    c.bench_function("vidc/dual stream vote", |b| {
        b.iter(|| {
            let d = Demand::stream(black_box(dec), 64000).unwrap();
            let e = Demand::stream(black_box(enc), 0).unwrap();
            black_box(policy.select(d.combine(e).unwrap()).unwrap())
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
