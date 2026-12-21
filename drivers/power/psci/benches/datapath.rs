//! Firmware entry without a conduit switch.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use psci::{Format, Operation, PowerState};
fn bench(c: &mut Criterion) {
    c.bench_function("psci/suspend", |b| {
        b.iter(|| {
            let s = PowerState::decode(Format::Extended, black_box(0x4000_0033)).unwrap();
            Operation::CpuSuspend.frame([
                u64::from(s.encode(Format::Extended).unwrap()),
                black_box(0x1000),
                black_box(3),
            ])
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
