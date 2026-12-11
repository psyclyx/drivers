//! Data-path cost against a frame with no device behind it (`ArrayMmio`):
//! arming a one-shot (a `CTL` read, a counter read, a 64-bit `CVAL` store,
//! a `CTL` store), the interrupt handler (a `CTL` read, a store), and the
//! tick/nanosecond conversions.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_arm_timer::clock::{ns_to_ticks, ticks_to_ns};
use pure_arm_timer::{ArchTimer, Config, MemFrame, Timer};
use pure_hw::ArrayMmio;

/// A 4 KiB frame; the registers live in the first 64 bytes.
type Regs = ArrayMmio<16>;

fn timer(regs: &Regs) -> ArchTimer<MemFrame<&Regs>> {
    regs.set_word(0x10, 62_500_000);
    regs.set_word(0x08, 0x1234_5678);
    ArchTimer::new(MemFrame::new(regs), Config::for_cpu(Timer::Virt, None)).unwrap()
}

/// What a reader inspects with `cargo asm`: one re-arm.
#[inline(never)]
pub fn probe_set_next_event(t: &ArchTimer<MemFrame<&Regs>>, delta: u64) -> bool {
    t.set_next_event(delta).is_ok()
}

fn bench(c: &mut Criterion) {
    let regs = Regs::new();
    let t = timer(&regs);
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("set_next_event", |b| {
        b.iter(|| black_box(probe_set_next_event(&t, black_box(62_500))));
    });
    g.bench_function("handle_irq_fired", |b| {
        b.iter(|| {
            regs.set_word(0x3c, 0b101);
            black_box(t.handle_irq())
        });
    });
    g.bench_function("handle_irq_not_ours", |b| {
        regs.set_word(0x3c, 0b001);
        b.iter(|| black_box(t.handle_irq()));
    });
    g.bench_function("now_ns", |b| {
        b.iter(|| black_box(t.now_ns()));
    });
    g.bench_function("ticks_to_ns", |b| {
        b.iter(|| {
            black_box(ticks_to_ns(
                black_box(0x1234_5678_9abc),
                black_box(62_500_000),
            ))
        });
    });
    g.bench_function("ns_to_ticks", |b| {
        b.iter(|| black_box(ns_to_ticks(black_box(1_234_567_890), black_box(62_500_000))));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
