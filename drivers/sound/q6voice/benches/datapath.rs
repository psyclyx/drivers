//! Packed CVD preparation and vocoder packet handling.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use q6::voice::{Command, Control, Frame, Packet, id};
fn bench(c: &mut Criterion) {
    let mut data = [0; 4096];
    c.bench_function("q6voice/packet", |b| {
        b.iter(|| {
            let frame = Frame {
                media: id::AMR_WB,
                bytes: black_box(&[3; 62]),
            };
            let n = Packet {
                timestamp: 40,
                frame,
            }
            .write(&mut data)
            .unwrap();
            let pkt = Packet::parse(black_box(&data[..n])).unwrap();
            black_box(pkt.frame.media)
        });
    });
    c.bench_function("q6voice/create", |b| {
        b.iter(|| {
            let len = Command::Stream(black_box(Control::VOLTE))
                .write(&mut data)
                .unwrap();
            black_box(&data[..len]);
            black_box(len)
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
