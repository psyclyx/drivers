//! One change of corner.
#![allow(missing_docs)]
use cmd_db::Db;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{NopHal, hal::block_on};
use qcom_rpmh_regulator::{Bound, Controller, Scope, sm8850};
use qcom_rpmh_regulator_model::database;
use regulator::Level;
fn bench(c: &mut Criterion) {
    let table = database();
    let db = Db::new(table.as_slice()).unwrap();
    let h = NopHal::new();
    let mut b = rpmh_model::Model::default();
    let mut cx = Controller::<8>::new(Bound::new(sm8850::rail("cx.lvl").unwrap(), &db).unwrap());
    c.bench_function("rpmh-regulator/level", |bench| {
        bench.iter(|| {
            let mut p = cx.port(3, Scope::Both).unwrap();
            block_on(p.level(&mut b, &h, black_box(256)), || {}).unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
