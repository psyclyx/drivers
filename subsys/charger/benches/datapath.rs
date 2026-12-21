//! Fixed supply selection and PPS envelope clipping.
#![allow(missing_docs)]
use charger::{Point, pd::Port};
use charger_model::{Model, Partner, config};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{NopHal, hal::block_on};
fn bench(c: &mut Criterion) {
    let mut p = Port::new(config()).unwrap();
    let mut phy = Model::source(Partner::default());
    block_on(
        p.worker(&mut phy, &mut (), &NopHal)
            .attach(false, false, false),
        || {},
    )
    .unwrap();
    block_on(p.worker(&mut phy, &mut (), &NopHal).discover(false), || {}).unwrap();
    c.bench_function("charger fixed", |b| {
        b.iter(|| black_box(p.best_fixed(black_box(12_000_000))));
    });
    c.bench_function("charger PPS", |b| {
        b.iter(|| {
            black_box(p.programmable(
                black_box(3),
                black_box(Point {
                    uv: 8_900_000,
                    ua: 2_000_000,
                }),
            ))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
