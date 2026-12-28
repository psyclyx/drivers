//! Stream table placement and the board sequence.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_pcie::{PhySequence, StreamEntry, wire::StreamTable};

fn bench(c: &mut Criterion) {
    let entries: Vec<_> = (0..16)
        .map(|i| StreamEntry {
            requester: 0x100 + i * 37,
            sid: i as u8,
        })
        .collect();
    c.bench_function("stream table", |b| {
        b.iter(|| StreamTable::new(black_box(&entries)));
    });
    let words: Vec<_> = (0..240).flat_map(|i| [i * 4, i, 0]).collect();
    c.bench_function("sequence", |b| {
        b.iter(|| {
            PhySequence::new(black_box(&words)).map(|s| s.iter().fold(0, |x, w| x ^ w.value))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
