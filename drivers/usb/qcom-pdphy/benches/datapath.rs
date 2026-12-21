//! PHY command and completion encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_pdphy::{Irq, Tx};
use qcom_pdphy_model::packet;
fn bench(c: &mut Criterion) {
    let tx = Tx::Message(packet());
    c.bench_function("qcom-pdphy/tx", |b| b.iter(|| black_box(tx).control()));
    c.bench_function("qcom-pdphy/irq", |b| {
        b.iter(|| black_box(Irq(0x18)).completion(false));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
