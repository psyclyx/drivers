//! Application-side queue operations.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_gnss::{MAX_TX, Queue, padded};
use ipc::Packet;

fn benches(c: &mut Criterion) {
    c.bench_function("GNSS word padding", |b| b.iter(|| padded(black_box(1021))));
    let mut tx = [0; MAX_TX];
    let mut rx = [0; MAX_TX];
    let mut lengths = [0];
    let body = [17; MAX_TX - 1];
    c.bench_function("GNSS queue full write", |b| {
        b.iter(|| {
            let mut queue = Queue::new(&mut tx, &mut rx, &mut lengths).unwrap();
            assert!(queue.try_send(black_box(&body)).unwrap());
            black_box(queue.pending_tx());
        });
    });
}
criterion_group!(datapath, benches);
criterion_main!(datapath);
