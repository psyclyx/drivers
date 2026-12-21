//! Validate an AoC IPC directory and transfer ring audio.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_aoc::{Config, Controller, Kind};
use google_aoc_model::{Layout, duplex};
use gs_mailbox::Mailbox;
use hw::{NopHal, dma::HostDma, testing::ZeroMmio};
fn bench(c: &mut Criterion) {
    let table = Layout::new(&[
        duplex("control", Kind::Queue, 32, 8),
        duplex("stream", Kind::Ring, 4096, 1),
    ]);
    let mut data = HostDma::new(table.bytes, hw::BusAddr(0x1000));
    let mut controller = Controller::new(ZeroMmio, &mut data, Config::LINUX).unwrap();
    controller.handoff(&NopHal, 0).unwrap();
    let mb = Mailbox::new(ZeroMmio, gs_mailbox::Config::AOC).unwrap();
    c.bench_function("google-aoc/find", |b| {
        b.iter(|| controller.find(black_box(b"stream")).unwrap());
    });
    let mut port = controller.open(1, &mb, 0, &NopHal).unwrap();
    c.bench_function("google-aoc/ring-256", |b| {
        b.iter(|| port.overwrite(black_box(&[4; 256])).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
