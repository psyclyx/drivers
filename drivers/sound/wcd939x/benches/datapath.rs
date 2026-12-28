//! Path expansion and channel placement.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use wcd939x::{Clock, Headphone, Headphones, Mode, Playback, Signals, Stream};
fn bench(c: &mut Criterion) {
    let side = Some(Headphone {
        gain: 4,
        compander: true,
    });
    let path = Playback::Headphones(Headphones {
        left: side,
        right: side,
        mode: Mode::HLoHiFi,
        stream: Stream::Pcm(Clock::Mhz9p6),
        crosstalk: None,
    });
    c.bench_function("signals", |b| b.iter(|| black_box(path).signals()));
    c.bench_function("binding", |b| {
        b.iter(|| black_box(Signals::PCM_R).binding());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
