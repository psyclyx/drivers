//! Validate settings before executing a clock program.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::time::us;
use s5910::{Config, Step};
fn bench(c: &mut Criterion) {
    let steps: [Step; 32] = core::array::from_fn(|i| Step {
        delay: us(i as u64),
        register: 0x211 + i as u16,
        value: i as u8,
    });
    c.bench_function("s5910_validate", |b| {
        b.iter(|| black_box(Config::new(4, black_box(&steps), black_box(&steps)).validate()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
