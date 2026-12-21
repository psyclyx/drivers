//! Pure route encoding and paired service planning.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use pablo_votf::{Config, Endpoint, Module, Node, Rate, Route, Service, Sink};
fn bench(c: &mut Criterion) {
    let cfg = Config::new([
        Node::new(1, Module::Server16x16),
        Node::new(2, Module::Agent6x4),
    ]);
    let route = Route::new(Endpoint::new(1, 13), Endpoint::new(2, 2));
    let plan = Service {
        route,
        writer: Some(Rate::lines(2, 8)),
        reader: Some(Sink::new(Rate::packed(1920, 10, 2, 8), 1080)),
    };
    c.bench_function("votf_route", |b| {
        b.iter(|| black_box(black_box(route).rejection().unwrap()));
    });
    c.bench_function("votf_mixed", |b| {
        b.iter(|| black_box(black_box(plan).validate(black_box(&cfg))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
