//! Votes around one frame.
#![allow(missing_docs)]
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_cesta::{Demand, Mode};
use qcom_cesta_model::{Bus, Model, Votes, bind};
use sim::{DMA_BASE, Sim};
fn bench(c: &mut Criterion) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let (mut v, mut votes) = (bind(s.mmio()), Votes::default());
    v.start(&s).unwrap();
    let mode = Mode::Command {
        interface: 1,
        sleep: true,
    };
    c.bench_function("cesta/frame", |b| {
        b.iter(|| {
            s.run_within(hw::time::ms(50), async {
                v.begin(&s, &mut votes, &mut Bus(1), 1, mode, Demand::Most)
                    .await
                    .unwrap();
                v.complete(&s, &mut votes, &mut Bus(1), 1).await.unwrap();
            })
            .unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
