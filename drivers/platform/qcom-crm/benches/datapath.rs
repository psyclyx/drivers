//! Applying the votes of a hardware client.
#![allow(missing_docs)]
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_crm::Controller;
use qcom_crm_model::{Model, ModelConfig};
use rpmh::crm::Crm;
use sim::{DMA_BASE, Sim};
fn bench(c: &mut Criterion) {
    let cfg = ModelConfig::DISPLAY;
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut crm = Controller::new(s.mmio(), cfg.platform);
    crm.start(&s).unwrap();
    c.bench_function("crm/apply", |b| {
        b.iter(|| {
            s.run_within(hw::time::ms(50), crm.apply(&s, 0))
                .unwrap()
                .unwrap();
            s.with_device(|d, _| d.frame(0));
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
