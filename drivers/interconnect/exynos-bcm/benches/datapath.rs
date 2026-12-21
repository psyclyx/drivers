//! Event assignment and accumulator decode.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_bcm::{Event, Group, Mode, Sample};
fn bench(c: &mut Criterion) {
    c.bench_function("bcm/group", |b| {
        b.iter(|| {
            let mut group = Group::EMPTY;
            group.extend(black_box([
                Event::RD_REQ,
                Event::WR_REQ,
                Event::SUM_RD_LAT,
                Event::MAX_WR_LAT,
                Event::CYCLES,
            ]))
        });
    });
    let mut bytes = [0u8; 96];
    bytes[11] = 128;
    c.bench_function("bcm/accumulator", |b| {
        b.iter(|| Sample::parse(black_box(&bytes), Mode::Accumulator, 0));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
