//! Receive route validation and DMA field encoding.
#![allow(missing_docs)]
use bolero::{Aux, Family, Mix, Output, Playback, Sidetone, Source, dma_input};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let output = Output::Aux(Aux {
        high_pass: true,
        soft_clip: false,
        limiter: false,
    });
    let route = Playback {
        output,
        main: [Source::Receive(2), Source::Receive(3), Source::Zero],
        rate: 48_000,
        width: 24,
        gain: -12,
        sidetone: Sidetone::Off,
        mix: Some(Mix {
            input: 5,
            rate: 16_000,
            width: 16,
            gain: -6,
        }),
    };
    c.bench_function("bolero/mixer", |b| {
        b.iter(|| black_box(route).mux(Family::Integer));
    });
    c.bench_function("bolero/channel", |b| b.iter(|| dma_input(black_box(4))));
}
criterion_group!(benches, bench);
criterion_main!(benches);
