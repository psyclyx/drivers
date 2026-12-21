//! CHRE nanoapp packet round trips and compact logs.
#![allow(missing_docs)]
use chre::{Envelope, Message, logs::Records, wire::Nanoapp};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let message = Message::Nanoapp(Nanoapp::new(7, 3, 2, &[0x5a; 512]));
    let packet = Envelope {
        client: 14,
        message,
    };
    let mut bytes = [0; 1024];
    c.bench_function("chre/encode", |b| {
        b.iter(|| black_box(packet).encode(&mut bytes).unwrap());
    });
    let n = packet.encode(&mut bytes).unwrap();
    c.bench_function("chre/parse", |b| {
        b.iter(|| Envelope::parse(black_box(&bytes[..n])).unwrap());
    });
    let record = [0x13, 1, 2, 3, 4, 2, 4, 6];
    let logs = record.repeat(96);
    c.bench_function("chre/logs", |b| {
        b.iter(|| Records::v2(black_box(&logs)).count());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
