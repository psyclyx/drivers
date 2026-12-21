//! Measure event dispatch and cleanup encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::NopHal;
use qcom_ssr::{Controller, Demand, Node, Protocol, wire::Cleanup};
fn bench(c: &mut Criterion) {
    let h = NopHal::new();
    c.bench_function("cleanup frame", |b| {
        b.iter(|| {
            black_box(
                Cleanup {
                    sequence: black_box(7),
                    name: black_box(b"peer"),
                }
                .bytes()
                .unwrap(),
            )
        });
    });
    let mut nodes = [
        Node::new(b"source", None, Some(Protocol::Ssctl), true),
        Node::new(b"peer", None, Some(Protocol::Ssctl), true),
    ];
    let mut controller = Controller::new(&mut nodes, &[]).unwrap();
    c.bench_function("restart dispatch", |b| {
        b.iter(|| {
            controller.begin(&h, Demand::Crash(0)).unwrap();
            while let Some(task) = controller.next(&h).unwrap() {
                controller.complete(black_box(task.ticket)).unwrap();
            }
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
