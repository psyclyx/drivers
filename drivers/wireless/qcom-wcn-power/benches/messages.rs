//! AOP request formatting and planning.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_wcn_power::{Message, PmuPin, aop::Sequence, canoe};
fn bench(c: &mut Criterion) {
    c.bench_function("wcn_aop_message", |b| {
        b.iter(|| Message::voltage("rf", "S2J1", Sequence::Up, black_box(876)));
    });
    c.bench_function("wcn_pmu_plan", |b| {
        let pins = canoe::REGULATORS.pins;
        let need = core::array::from_fn::<_, 10, _>(|i| PmuPin {
            name: pins[i].0,
            wake: Some(870 + i as u32),
            sleep: None,
        });
        b.iter(|| canoe::REGULATORS.plan(black_box(&need)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
