//! Routing and vote computation.
#![allow(missing_docs)]
use cmd_db::aux::Bcm;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_icc_rpmh::{
    Scope,
    canoe::BCMS,
    id,
    topology::Route,
    vote::{Hold, Request, vote},
};
fn bench(c: &mut Criterion) {
    let route = Route::find(id::MASTER_GFX3D, id::SLAVE_EBI1).unwrap();
    let r = [Request {
        route,
        scope: Scope::ALWAYS,
        average: 1_000_000,
        peak: 2_000_000,
    }; 16];
    let f = Bcm {
        unit: 400_000,
        width: 4,
        vcd: 0,
    };
    c.bench_function("icc-rpmh/route", |b| {
        b.iter(|| Route::find(black_box(id::MASTER_QUP_1), id::SLAVE_EBI1));
    });
    let mc = BCMS.iter().find(|b| b.name == "MC0").unwrap();
    c.bench_function("icc-rpmh/vote 16 clients", |b| {
        b.iter(|| vote(mc, f, 0, true, Hold::default(), &black_box(&r).iter()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
