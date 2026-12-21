//! Encode and check an ETM request.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qmi::{
    Message,
    coresight::{REQUEST, SetEtm},
};
fn bench(c: &mut Criterion) {
    let mut data = [0; REQUEST];
    c.bench_function("remote-etm/state", |b| {
        b.iter(|| {
            SetEtm(black_box(true))
                .write(&mut data, black_box(1))
                .unwrap();
            black_box(SetEtm::parse(Message::parse(black_box(&data)).unwrap()).unwrap());
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
