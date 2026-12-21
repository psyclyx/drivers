//! H:4 decoding, payload validation and in-band arbitration.
#![allow(missing_docs)]
use bt_hci::PacketType;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hci_uart::{
    ibs::{Ibs, Policy},
    wire::{Decoder, Protocol, Signal, valid_tx},
};
use hw::{Instant, time::ms};
fn bench(c: &mut Criterion) {
    let mut packet = [0; 1029];
    packet[..5].copy_from_slice(&[2, 1, 0x20, 0, 4]);
    let mut rx = [0; 1028];
    c.bench_function("H4 ACL", |b| {
        b.iter(|| {
            let mut d = Decoder::new(&mut rx, Protocol::Qca).unwrap();
            let result = d.feed(black_box(&packet));
            black_box(&rx);
            result
        });
    });
    c.bench_function("H4 TX validation", |b| {
        b.iter(|| valid_tx(PacketType::Acl, black_box(&packet[1..])));
    });
    c.bench_function("IBS wake grant", |b| {
        b.iter(|| {
            let mut ibs = Ibs::new(Policy {
                retransmit: ms(100),
                idle: ms(2000),
                attempts: 20,
            });
            let now = Instant::ZERO;
            ibs.sent(now, Signal::Wake);
            ibs.received(now, black_box(Signal::Ack));
            ibs.action(now, true, false)
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
