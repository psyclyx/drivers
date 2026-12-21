//! Service packet metadata checks.
#![allow(missing_docs)] // Criterion generates a public function.
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use exynos_hdcp::wire::{Command, MAX_PACKET, Operation};
fn bench(c: &mut Criterion) {
    let cmd = Command::Protocol(Operation::Certificate);
    let mut reply = [0; MAX_PACKET];
    reply[0] = 1;
    reply[3] = 0x80;
    reply[12] = 1;
    c.bench_function("hdcp_reply", |b| {
        b.iter(|| black_box(cmd).reply(black_box(&reply)).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
