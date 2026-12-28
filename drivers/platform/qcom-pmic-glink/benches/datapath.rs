//! Property read round trip and limit check.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::NopHal;
use qcom_pmic_glink::{
    CellVoltage, Controller, MAX_MESSAGE, Protection, Role, Telemetry, Timeouts,
};
use qcom_pmic_glink_model::Model;
fn bench(criterion: &mut Criterion) {
    let h = NopHal::new();
    let mut m = Model::default();
    let mut rx = [0; MAX_MESSAGE];
    let mut link = Controller::new(Role::Router, Timeouts::LINUX, &mut rx).unwrap();
    link.start(&h).unwrap();
    criterion.bench_function("pmic-glink/notify", |b| {
        b.iter(|| {
            m.notify(black_box(0x30));
            link.pump(&h, &mut m).unwrap()
        });
    });
    let p = Protection {
        max_cell: CellVoltage::cell(4_500_000).unwrap(),
        max_ua: 9_000_000,
        min_temperature: 0,
        max_temperature: 4500,
    };
    let t = Telemetry {
        cell_uv: 4_000_000,
        ua: 5_000_000,
        temperature: 2500,
    };
    criterion.bench_function("pmic-glink/protect", |b| b.iter(|| p.check(black_box(t))));
}
criterion_group!(benches, bench);
criterion_main!(benches);
