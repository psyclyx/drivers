//! Container checks and message encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use tfa98xx::Container;
fn bench(c: &mut Criterion) {
    let file = tfa98xx_model::builder::example();
    c.bench_function("tfa98xx_parse", |b| {
        b.iter(|| Container::parse(black_box(&file)).is_ok());
    });
    let device = Container::parse(&file).unwrap().devices().next().unwrap();
    let music = device.profile(0).unwrap();
    c.bench_function("tfa98xx_messages", |b| {
        b.iter(|| {
            let mut out = [0; 16];
            let mut n = 0;
            device.messages(black_box(&music), 0, |m| {
                n += m.write(&mut out).unwrap_or(0);
            });
            n
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
