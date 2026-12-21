//! System pipe descriptor publication arithmetic.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use dma::bam::{Descriptor, Flags, Pipe, scatter};
use hw::{BusAddr, Segment};
use qcom_bam::Cursor;
fn bench(c: &mut Criterion) {
    let mut cursor = Cursor::new(1024).unwrap();
    c.bench_function("BAM enqueue and reclaim", |b| {
        b.iter(|| {
            let pos = cursor.push().unwrap();
            black_box(cursor.completed(cursor.tail()));
            assert_eq!(cursor.pop(), Some(pos));
        });
    });
    let sg = [Segment::new(BusAddr(0x1_0000_0000), 131_072)];
    let mut slots = [Descriptor::EMPTY; 8];
    c.bench_function("BAM split and encode", |b| {
        b.iter(|| {
            let n = scatter(black_box(&sg), 32704, Flags::EOT | Flags::NWD, &mut slots).unwrap();
            for d in &slots[..n] {
                black_box(d.encode(Pipe::Consumer).unwrap());
            }
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
