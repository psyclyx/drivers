//! Build a scope and comparator plan from detected trace capabilities.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight::TraceId;
use coresight_etm::{Caps, Config, Filter, Match, Range, Scope, regs::ETMV4};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let cap = Caps::decode(ETMV4, [0, 0, 0, 0x7f_0000, 8, 7 << 16], 0, false).unwrap();
    let ranges: [Range; 8] = core::array::from_fn(|i| Range {
        start: (i as u64 + 1) << 16,
        end: (i as u64 + 2) << 16,
        context: Match::Any,
        exclude: false,
    });
    let cfg = Config {
        filter: Filter::Ranges(&ranges),
        ..Config::new(TraceId::new(1), Scope::User)
    };
    c.bench_function("ETM plan", |b| {
        b.iter(|| black_box(cfg).plan(black_box(cap), false).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
