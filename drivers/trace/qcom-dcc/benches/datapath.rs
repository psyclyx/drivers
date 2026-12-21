//! Pack a list of peripheral counter reads.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::Reg;
use qcom_dcc::{Bus, Counters, List};
fn bench(c: &mut Criterion) {
    let bank = Counters::new(Bus::Ahb, 0x1000, 1024).unwrap();
    let reads: [_; 64] = core::array::from_fn(|i| bank.read(Reg::new(12 * i), 2).unwrap());
    c.bench_function("dcc/pack", |b| {
        b.iter(|| {
            let list = List::new(3, black_box(&reads)).unwrap();
            list.encode(|w| {
                black_box(w);
            });
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
