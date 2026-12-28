//! Weighing one rate request.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_mmrm::{CANOE, Domain, Ledger, Priority, Request};
fn bench(c: &mut Criterion) {
    let mut ledger = Ledger::new(&CANOE);
    let rates = [(300_000_000, 64), (600_000_000, 256)];
    let id = ledger
        .register(Domain::Display, 68, Priority::High, &rates, None)
        .unwrap();
    c.bench_function("propose", |b| {
        b.iter(|| ledger.propose(id, black_box(Request::rate(600_000_000))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
