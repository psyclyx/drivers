//! Cost of the pure pieces and the register sequences against a
//! register array: the divider computation (`rational_best_approximation`
//! with the power-of-two prescale) for a UART baud clock, a clock rate
//! change, the LTR encoding and update, and the probe-time `init`.

#![allow(missing_docs)]

use core::hint::black_box;

use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::{ArrayMmio, NopHal};
use intel_lpss::wire::clock::set_rate;
use intel_lpss::wire::ltr_value;
use intel_lpss::{Board, Config, Controller, Quirks};

/// The private block (256 bytes).
type Regs = ArrayMmio<64>;

fn cfg(board: Board) -> Config {
    Config {
        info: board.info(),
        quirks: Quirks::NONE,
        bar_addr: 0xfe03_0000,
    }
}

fn bench(c: &mut Criterion) {
    let regs = Regs::new();
    regs.set_word(0xfc, 1 << 4); // a UART
    let mut lpss = Controller::new(&regs, cfg(Board::BxtUart)).unwrap();
    let hal = NopHal::new();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));
    g.bench_function("set_rate_115200", |b| {
        b.iter(|| black_box(set_rate(black_box(1_843_200), black_box(100_000_000))));
    });
    g.bench_function("set_rate_1khz_prescaled", |b| {
        b.iter(|| black_box(set_rate(black_box(1_000), black_box(100_000_000))));
    });
    g.bench_function("set_clock_rate", |b| {
        b.iter(|| black_box(lpss.set_clock_rate(black_box(3_686_400)).unwrap()));
    });
    g.bench_function("ltr_value", |b| {
        b.iter(|| black_box(ltr_value(black_box(0), black_box(Some(3000)))));
    });
    g.bench_function("set_latency_tolerance", |b| {
        let mut us = 0u32;
        b.iter(|| {
            us = (us + 1) % 2000;
            black_box(lpss.set_latency_tolerance(Some(us)).unwrap())
        });
    });
    g.bench_function("init", |b| {
        b.iter(|| black_box(lpss.init(&hal).is_ok()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
