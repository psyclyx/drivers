//! The per-command cost a transport pays for SCSI: building a READ (10) /
//! READ (16) CDB, and decoding a fixed-format sense block (what every
//! `CHECK CONDITION` goes through) and READ CAPACITY (16) data.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_scsi::{Command, ReadCapacity16, Sense, SenseKey, fixed_sense, sense::asc};

fn bench(crit: &mut Criterion) {
    let mut group = crit.benchmark_group("codecs");
    group.throughput(Throughput::Elements(1));

    group.bench_function("read10_build", |b| {
        b.iter(|| black_box(Command::read10(black_box(0x1234), black_box(8), false, 512)));
    });
    group.bench_function("read16_build", |b| {
        b.iter(|| {
            black_box(Command::read16(
                black_box(0x1_0000_1234),
                black_box(8),
                true,
                4096,
            ))
        });
    });
    let sense = fixed_sense(SenseKey::IllegalRequest, asc::LBA_OUT_OF_RANGE, 0);
    group.bench_function("sense_normalize", |b| {
        b.iter(|| black_box(Sense::normalize(black_box(&sense[..]))));
    });
    let mut rc = [0u8; ReadCapacity16::SIZE];
    rc[..8].copy_from_slice(&0x3f_ffffu64.to_be_bytes());
    rc[8..12].copy_from_slice(&512u32.to_be_bytes());
    group.bench_function("read_capacity16_parse", |b| {
        b.iter(|| black_box(ReadCapacity16::parse(black_box(&rc[..]))));
    });
    group.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
