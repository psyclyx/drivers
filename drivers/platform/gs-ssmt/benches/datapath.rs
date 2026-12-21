//! Profile preflight cost at the maximum table width.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use gs_ssmt::{Config, Mode, Policy, Rule, Setting};
fn main_bench(c: &mut Criterion) {
    let cfg = Config::full(u128::MAX, u128::MAX, u64::MAX);
    let rules: [Rule; 128] =
        core::array::from_fn(|i| Rule::new(1 << i, Policy::identity(Setting::Fixed(i as u8))));
    c.bench_function("ssmt/128-virtual-ids", |b| {
        b.iter(|| {
            black_box(cfg)
                .check(Some(Mode::Client), black_box(&rules))
                .unwrap()
        });
    });
}
criterion_group!(benches, main_bench);
criterion_main!(benches);
