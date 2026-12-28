//! The way into and out of the deepest state.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{Instant, NopHal};
use psci_domain::{Controller, Limits, Topology};
use smccc::psci::Format;

fn bench(c: &mut Criterion) {
    let mut idle = Controller::<8>::new(Topology::CANOE, 1).unwrap();
    idle.start(&NopHal, Format::Extended, true).unwrap();
    c.bench_function("psci-domain/last", |b| {
        b.iter(|| {
            let now = Instant::from_nanos(black_box(0));
            let plan = idle.enter(0, now, Limits::ANY).unwrap();
            idle.exit(plan, true).unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
