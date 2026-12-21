//! Plan successive fill windows on a CPU with both memory workarounds.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight_trbe::{Caps, Errata, Page, Window};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let caps = Caps::decode(0x410f_d470, 0x1100_0000_0000, 4, Errata::NONE).unwrap();
    c.bench_function("TRBE fill interval", |b| {
        b.iter(|| {
            let w = black_box(Window {
                offset: 128,
                bytes: 131_072,
            });
            w.layout(black_box(caps), 0x4000_0000, 262_144, Page::K4)
                .unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
