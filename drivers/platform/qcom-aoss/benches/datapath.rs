//! One message round trip.
#![allow(missing_docs)]
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_aoss_model::{Model, ModelConfig, controller};
use rpmh::aoss::Aoss;
use sim::{DMA_BASE, Sim};
fn bench(c: &mut Criterion) {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut q = controller(s.mmio(), &s).unwrap();
    let limit = hw::time::s(5);
    s.run_within(limit, q.start(&s)).unwrap().unwrap();
    c.bench_function("aoss/send", |b| {
        b.iter(|| {
            s.run_within(limit, q.send(&s, b"{class: ddr, action: freqsync}"))
                .unwrap()
                .unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
