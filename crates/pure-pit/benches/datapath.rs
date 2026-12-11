//! Data-path cost against a register array with no device behind it: the
//! latch-and-read of `i8253_read` (one control write, two byte reads), a
//! one-shot arm (two byte writes), the periodic programming (three
//! writes), the `i8253_read` free-running rule and a control word encode.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::ArrayMmio;
use pure_pit::wire::{ClocksourceState, Control};
use pure_pit::{Channel, Config, Controller};

/// The four byte registers in one dword.
type Regs = ArrayMmio<1>;

/// What a reader inspects with `cargo asm`: the clocksource read.
#[inline(never)]
pub fn probe_read_count(pit: &Controller<&Regs>) -> u16 {
    pit.read_count(Channel::Ch0)
}

fn bench(c: &mut Criterion) {
    let regs = Regs::new();
    let pit = Controller::new(&regs, Config::pc());
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("read_count", |b| {
        b.iter(|| black_box(probe_read_count(&pit)));
    });
    g.bench_function("set_next_event", |b| {
        b.iter(|| black_box(pit.set_next_event(black_box(0x1000)).is_ok()));
    });
    g.bench_function("set_periodic", |b| {
        b.iter(|| black_box(pit.set_periodic(black_box(100)).unwrap()));
    });
    g.bench_function("clocksource_read", |b| {
        let mut s = ClocksourceState::new();
        let mut j = 0u32;
        b.iter(|| {
            j = j.wrapping_add(1);
            black_box(s.read(black_box(5000), j, 11932).value)
        });
    });
    g.bench_function("control_encode", |b| {
        b.iter(|| black_box(black_box(Control::PERIODIC_CH0).encode()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
