//! PL330 instruction generation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{AmbaId, BusAddr, Segment};
use pl330::{Binding, Capabilities, Quirks, regs, wire::Encoding};
fn bench(c: &mut Criterion) {
    let caps = Capabilities::decode(
        AmbaId(0x0024_1330),
        regs::Config(0),
        regs::Data(63 << 20 | 3),
        0,
        0,
    )
    .unwrap();
    let encoder = Encoding {
        caps,
        binding: Binding {
            channel: 0,
            event: 0,
            request: None,
        },
        quirks: Quirks::NONE,
        extended: false,
    };
    let copy = dma::Transfer::Copy {
        source: Segment::new(BusAddr(0x1000), 65536),
        destination: BusAddr(0x20_0000),
    };
    let mut code = [0; 128];
    c.bench_function("compile_copy", |b| {
        b.iter(|| {
            let p = encoder.assemble(black_box(copy), code.len(), |i, s| {
                code[i..i + s.len()].copy_from_slice(s);
            });
            black_box(&code);
            p
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
