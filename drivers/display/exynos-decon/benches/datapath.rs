//! Mixer preparation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_decon::{
    Source, Window,
    ctrl::sram_word,
    mixer::{color_words, validate},
};
use scanout::Rect;
fn bench(c: &mut Criterion) {
    let bounds = Rect::from_size(1080, 2400);
    let windows: [Window; 14] =
        core::array::from_fn(|i| Window::new(i as u8, Source::Channel(i as u8), bounds));
    c.bench_function("fourteen windows", |b| {
        b.iter(|| validate(black_box(&windows), 0x3fff, bounds));
    });
    c.bench_function("color", |b| {
        b.iter(|| color_words(black_box(0x1234_abcd), true));
    });
    c.bench_function("banks", |b| {
        b.iter(|| sram_word(black_box(0xa5)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
