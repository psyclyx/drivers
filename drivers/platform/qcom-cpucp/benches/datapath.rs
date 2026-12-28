//! Interrupt and fast channel paths.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::testing::ZeroMmio;
use qcom_cpucp::{Domain, FastLevel, Irq};
use scmi::{FastChannel, Version, perf};
fn bench(c: &mut Criterion) {
    let irq = Irq::new(ZeroMmio);
    c.bench_function("cpucp/spurious", |b| b.iter(|| irq.take(black_box(7))));
    let channel = FastChannel {
        address: 0,
        bytes: 4,
        rate_limit_us: 0,
        doorbell: None,
    };
    let fast = FastLevel::new(&channel, ZeroMmio, None::<ZeroMmio>).unwrap();
    let info = perf::Domain::parse(&[1 << 30, 0, 0, 0, 0, 0, 0, 0], Version(0x4_0000)).unwrap();
    let domain = Domain { id: 0, info };
    let level = perf::Level::default();
    c.bench_function("cpucp/fast_level", |b| {
        b.iter(|| fast.set(&domain, black_box(&level)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
