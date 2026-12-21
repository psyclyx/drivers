//! Register slicing and scheduling arithmetic.
#![allow(missing_docs)] // Criterion generates a public function.
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use slimbus::{Element, Flow, Format, Framer, Schedule};
fn bench(c: &mut Criterion) {
    c.bench_function("slimbus_element", |b| {
        b.iter(|| Element::new(black_box(0x810), black_box(12)).unwrap());
    });
    let f = Framer::new(24_576_000).unwrap();
    c.bench_function("slimbus_fractional", |b| {
        b.iter(|| Schedule::new(f, Flow::Source, Format::pcm(black_box(44_100), 16)).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
