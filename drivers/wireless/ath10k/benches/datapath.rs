//! CE and HTT wire operations.
#![allow(missing_docs)]
use ath10k::{
    ce::Descriptor,
    htt::{Encapsulation, Event, Options, Packet},
};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, Segment};

fn bench(c: &mut Criterion) {
    let segments = [
        Segment::new(BusAddr(0x1_0000_0000), 512),
        Segment::new(BusAddr(0x2_0000_0000), 960),
    ];
    c.bench_function("CE source", |b| {
        b.iter(|| {
            Descriptor::source(black_box(segments[0]), 17, true)
                .unwrap()
                .encode()
        });
    });
    c.bench_function("HTT TX bank", |b| {
        b.iter(|| {
            let packet = Packet {
                fragments: black_box(&segments),
                len: 1472,
                vdev: 1,
                tid: 2,
                mode: Encapsulation::Ethernet,
                options: Options::NONE,
                checksum: true,
                frequency: None,
            };
            packet.encode(5, BusAddr(0x3_0000_0000)).unwrap()
        });
    });
    c.bench_function("HTT completion", |b| {
        b.iter(|| {
            let input = black_box([7, 0, 4, 0, 1, 0, 2, 0, 3, 0, 4, 0]);
            let Event::Tx(v) = Event::parse(&input).unwrap() else {
                unreachable!()
            };
            v.records().map(|v| u32::from(v.id)).sum::<u32>()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
