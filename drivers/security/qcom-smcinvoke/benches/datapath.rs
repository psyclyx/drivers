//! Transport table assembly and reply validation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, bytes::DmaBytes, dma::HostDma};
use qtee::{Arguments, Kind, Message, Object, Operation};
fn bench(c: &mut Criterion) {
    let args = Arguments {
        input: &[16, 32],
        output: &[64],
        objects: &[Object(4)],
        returned: 0,
    };
    let request = Message::plan(Kind::Direct, Object(2), Operation(7), args).unwrap();
    let mut mem = HostDma::new([0; 4096], BusAddr(4096));
    request.encode(mem.bytes_mut()).unwrap();
    c.bench_function("smcinvoke/table", |b| {
        b.iter(|| Message::plan(Kind::Direct, Object(2), Operation(7), black_box(args)));
    });
    c.bench_function("smcinvoke/reply", |b| {
        b.iter(|| request.read_reply(&DmaBytes(black_box(&mem))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
