//! Decode a connector status and encode a command.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use ucsi::{Command, ConnectorStatus, PowerRole, Version};
fn bench(c: &mut Criterion) {
    let raw = [0x5a; ConnectorStatus::LEN];
    c.bench_function("ucsi/status", |b| {
        b.iter(|| {
            let s = ConnectorStatus::new(Version::V2_1, black_box(raw));
            (s.connected(), s.power(), s.request(), s.measured())
        });
    });
    c.bench_function("ucsi/pdos", |b| {
        b.iter(|| Command::pdos(black_box(1), true, PowerRole::Source, 0, 4));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
