//! GPI serial request packing and event decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use dma::gpi::{Clock, Operation, Protocol, Request, Spi, Transfer, Tx};
use hw::{BusAddr, Segment};
use qcom_gpi::wire::{Event, Plan, Tre};
const SPI: Spi = Spi {
    select: 1,
    bits: 8,
    cpol: true,
    cpha: false,
    loopback: false,
    active_high: false,
    fragment: false,
    delay: 0,
    setup: 3,
    gap: 4,
};
const CLK: Clock = Clock {
    index: 1,
    divider: 12,
};
fn bench(c: &mut Criterion) {
    let req = Request::Transfer(Transfer {
        clock: CLK,
        operation: Operation::Spi(SPI),
        tx: Some(Tx::Buffer(Segment::new(BusAddr(0x1000), 4096))),
        rx: Some(Segment::new(BusAddr(0x2000), 4096)),
    });
    let data = Tre([0x1234_0010, 0, 0x0200_1000, 0x22_0000]).bytes();
    c.bench_function("paired descriptors", |b| {
        b.iter(|| black_box(Plan::new(Protocol::Spi, black_box(req)).unwrap()));
    });
    c.bench_function("TCE", |b| {
        b.iter(|| black_box(Event::decode(black_box(&data), 0).unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
