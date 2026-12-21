//! Queue and image descriptor preparation.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use pablo_cmdq::wire::{Command, Header, Mode, groups};
fn bench(c: &mut Criterion) {
    c.bench_function("pablo_image_four_frames", |b| {
        b.iter(|| {
            let frame = black_box(0x1234u16);
            let mut image = [[0; 4]; 32];
            for (i, header) in image.iter_mut().enumerate() {
                *header = Header {
                    frame,
                    mode: Mode::Increment,
                    payload: 0x8000 + i as u32 * 64,
                    register: 0x1000 + i as u32 * 64,
                    words: 16,
                }
                .encode()
                .unwrap();
            }
            black_box(image);
            for index in 0..4 {
                black_box(
                    Command {
                        address: 0x4000,
                        headers: 32,
                        frame,
                        groups: groups(0xbf, index, 4).unwrap(),
                        index,
                    }
                    .encode()
                    .unwrap(),
                );
            }
        });
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
