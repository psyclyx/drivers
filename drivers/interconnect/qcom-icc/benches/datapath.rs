//! ICC routing and request aggregation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_icc::{
    Bandwidth, Config, Path, Plan, Request,
    holi::{MASTER_MDP_PORT0, SLAVE_EBI},
};
fn bench(c: &mut Criterion) {
    c.bench_function("media path", |b| {
        b.iter(|| Path::new(black_box(MASTER_MDP_PORT0), black_box(SLAVE_EBI)));
    });
    let client = Request {
        path: Path::new(MASTER_MDP_PORT0, SLAVE_EBI).unwrap(),
        bandwidth: Bandwidth::kbps(450_000, 1_700_000),
        active_only: false,
    };
    let clients = [Some(client); 8];
    c.bench_function("aggregate", |b| {
        b.iter(|| Plan::calculate(&Config::HOLI, black_box(&clients), &[], false));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
