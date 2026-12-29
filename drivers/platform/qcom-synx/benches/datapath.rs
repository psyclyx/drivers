//! A fence made, waited for, signalled and released.
#![allow(missing_docs)]
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_synx::{Table, status};
use qcom_synx_model::{Region, STRIDE};

fn bench(c: &mut Criterion) {
    let region = Region::phone(1);
    let mut t = Table::new(region.clone(), STRIDE).unwrap();
    t.start();
    c.bench_function("qcom-synx/create+wait+signal+release", |b| {
        b.iter(|| {
            let h = t.create(0).unwrap();
            assert_eq!(t.wait(h), Ok(None));
            t.signal(h, status::SUCCESS).unwrap();
            t.release(h).unwrap();
            region.told().len()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
