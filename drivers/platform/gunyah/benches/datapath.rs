//! Doorbell and queue paths.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gunyah::{Bell, Hypervisor, Receiver, Sender};
struct Quiet;
impl Hypervisor for Quiet {
    fn call(&self, _: u16, args: [u64; 4]) -> [u64; 4] {
        [0, args[1], 0, 0]
    }
    fn send(&self, _: u16, _: u64, _: &[u8], _: u64) -> [u64; 2] {
        [0, 1]
    }
    fn receive(&self, _: u16, _: u64, _: &mut [u8]) -> [u64; 3] {
        [60, 0, 0]
    }
}
fn bench(c: &mut Criterion) {
    let bell = Bell::new(Quiet, 1);
    c.bench_function("gunyah/ring", |b| b.iter(|| bell.ring(black_box(1))));
    let tx = Sender::new(Quiet, 1);
    let message = [0; 240];
    c.bench_function("gunyah/send", |b| {
        b.iter(|| tx.send(black_box(&message), true));
    });
    let rx = Receiver::new(Quiet, 1);
    let mut message = [0; 240];
    c.bench_function("gunyah/empty", |b| b.iter(|| rx.receive(&mut message)));
}
criterion_group!(benches, bench);
criterion_main!(benches);
