//! Current quantization and pulse planning.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use lm3644::{Budget, Limits, Plan, Request, Settings, Strobe, Variant};
const LIMITS: Limits = Limits {
    flash: Budget {
        channel_ua: [650_000, 450_000],
        total_ua: 820_000,
    },
    torch: Budget {
        channel_ua: [100_000, 120_000],
        total_ua: 165_000,
    },
    timeout_ms: 400,
};
fn benches(c: &mut Criterion) {
    c.bench_function("lm3644_brightness", |b| {
        b.iter(|| black_box(Variant::Tt).current_code(black_box(true), black_box(87_000)));
    });
    let request = Request::Flash {
        ua: [345_000, 150_000],
        timeout_ms: 80,
        strobe: Strobe::Edge,
    };
    c.bench_function("lm3644_plan", |b| {
        b.iter(|| {
            Plan::new(
                black_box(Variant::Tt),
                black_box(Settings::default()),
                black_box(LIMITS),
                black_box(request),
            )
        });
    });
}
criterion_group!(datapath, benches);
criterion_main!(datapath);
