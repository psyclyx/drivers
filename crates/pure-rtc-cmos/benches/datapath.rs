//! Data-path cost against a `Hal` with no device behind it: the register
//! pair is an array, so what remains is the driver's own work: one
//! `handle_irq` (index write, data read, decode), the BCD and hours
//! decoders, the calendar arithmetic.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::ArrayMmio;
use pure_rtc_cmos::wire::{Encoding, RtcTime, bcd2bin, time64_to_tm};
use pure_rtc_cmos::{Config, Controller};

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("handle_irq", |b| {
        let mmio = ArrayMmio::<1>::new();
        // Register D reads VRT so attach succeeds; register C holds AF|IRQF.
        mmio.set_word(0, 0x80 << 8);
        let mut rtc = Controller::new(&mmio, Config::default_pc()).unwrap();
        b.iter(|| black_box(rtc.handle_irq()));
    });

    g.bench_function("bcd2bin", |b| {
        b.iter(|| black_box(bcd2bin(black_box(0x59))));
    });

    g.bench_function("decode_hours_12h_bcd", |b| {
        let enc = Encoding {
            bcd: true,
            h24: false,
        };
        b.iter(|| black_box(enc.decode_hours(black_box(0x81))));
    });

    g.bench_function("time64_to_tm", |b| {
        b.iter(|| black_box(time64_to_tm(black_box(1_731_587_696))));
    });

    g.bench_function("tm_to_time64", |b| {
        let t = RtcTime::civil(2024, 11, 14, 12, 34, 56);
        b.iter(|| black_box(black_box(t).to_time64()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
