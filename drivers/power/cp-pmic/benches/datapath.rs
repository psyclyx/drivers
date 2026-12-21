//! PMIC command list validation.
#![allow(missing_docs)]
use core::hint::black_box;
use cp_pmic::{Config, Step};
use criterion::{Criterion, criterion_group, criterion_main};
use hw::time::us;
fn bench(c: &mut Criterion) {
    let steps: [Step; 9] = core::array::from_fn(|i| Step {
        delay: us(i as u64),
        register: 0x675 + i as u16,
        value: i as u8,
    });
    c.bench_function("cp_pmic_program", |b| {
        b.iter(|| black_box(Config::new(4, 0x44c, black_box(&steps)).validate()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
