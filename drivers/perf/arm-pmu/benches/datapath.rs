//! PMUv3 counter allocation and deltas.
#![allow(missing_docs)]
use arm_pmu::{Detected, Event, Unit, Width};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    fn caps(n: u8, long: bool, cycle: bool) -> Detected {
        Detected {
            unit: Unit::Core,
            version: if long { 6 } else { 4 },
            counters: n,
            cycle,
            long,
            common: 0,
            extended: 0,
            pmmir: 0,
            activity: 0,
            implementer: 0,
            id: 0,
        }
    }
    let d = caps(6, false, true);
    let e = Event {
        width: Width::Long,
        ..Event::raw(8)
    };
    c.bench_function("pmu/chain", |b| {
        b.iter(|| black_box(d).allocate(black_box(0x09), black_box(e), false));
    });
    let l = d.allocate(0, e, false).unwrap();
    c.bench_function("pmu/delta", |b| {
        b.iter(|| black_box(l).delta(black_box(19), black_box(u64::MAX - 4)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
