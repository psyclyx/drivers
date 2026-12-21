//! Current encoding and voltage sag planning.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_flash::{Battery, Input, Plan, Power};
use qcom_flash_model::{CONFIG, PULSE};
fn bench(c: &mut Criterion) {
    let b = Battery {
        ocv_uv: 3_880_000,
        resistance_uohm: 185_000,
        load_ua: 575_000,
    };
    c.bench_function("flash/current", |bench| {
        bench.iter(|| {
            let plan = Plan::new(CONFIG.channels, black_box(PULSE)).unwrap();
            Power::LINUX.budget(Input::Gauge(black_box(b)), plan)
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
