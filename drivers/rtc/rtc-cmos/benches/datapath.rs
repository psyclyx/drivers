//! Data-path cost with no device behind it: the register
//! pair is an array, so what remains is the driver's own work: one
//! `take_irq` (index write, data read, decode), the BCD and hours
//! decoders, the calendar arithmetic (`halos-rtc`). The benchmark ids keep
//! Linux's names (`handle_irq` is `cmos_interrupt`, `time64_to_tm` is
//! `rtc_time64_to_tm`) so the README's numbers stay comparable.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::ArrayMmio;
use rtc::{RtcTime, bcd2bin};
use rtc_cmos::wire::Encoding;
use rtc_cmos::{Config, Controller};

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("handle_irq", |b| {
        let mmio = ArrayMmio::<1>::new();
        // Register D reads VRT so attach succeeds; register C holds AF|IRQF.
        mmio.set_word(0, 0x80 << 8);
        let mut rtc = Controller::new(&mmio, Config::pc()).unwrap();
        b.iter(|| black_box(rtc.take_irq()));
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
        b.iter(|| black_box(RtcTime::from_secs(black_box(1_731_587_696))));
    });

    g.bench_function("tm_to_time64", |b| {
        let t = RtcTime::new(2024, 11, 14, 12, 34, 56);
        b.iter(|| black_box(black_box(t).to_secs()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
