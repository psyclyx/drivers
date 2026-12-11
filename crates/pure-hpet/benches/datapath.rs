//! Data-path cost against a register array with no device behind it:
//! one counter read, one `set_next_event` (counter read, comparator
//! write, counter read, compare), the `hpet_cnt_ahead` arithmetic, a
//! 64-bit counter read (three loads and a compare).

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hpet::wire::cnt_ahead;
use pure_hpet::{Config, Controller, Timer};
use pure_hw::ArrayMmio;

/// The 1 KiB block as 256 dwords.
type Regs = ArrayMmio<256>;

fn block() -> Regs {
    let m = Regs::new();
    // QEMU identity: 3 timers, 64-bit, legacy, 100 MHz.
    m.set_word(0x000, 0x8086_a201);
    m.set_word(0x004, 10_000_000);
    for n in 0..3 {
        m.set_word(0x100 + 0x20 * n, 0x30);
        m.set_word(0x104 + 0x20 * n, 0x00ff_0104);
    }
    m
}

/// What a reader inspects with `cargo asm`: the clockevent arm.
#[inline(never)]
pub fn probe_set_next_event(t: &mut Timer<&&Regs>, delta: u32) -> bool {
    t.set_next_event(delta).is_ok()
}

fn bench(c: &mut Criterion) {
    let regs = block();
    let hpet = Controller::new(&regs, Config::default_x86()).unwrap();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("read_counter", |b| {
        b.iter(|| black_box(hpet.read_counter()));
    });
    g.bench_function("read_counter64", |b| {
        b.iter(|| black_box(hpet.read_counter64()));
    });
    g.bench_function("set_next_event", |b| {
        let mut t = hpet.timer_ref(0).unwrap();
        let mut cnt = 0u32;
        b.iter(|| {
            // The "device" advances between arms.
            cnt = cnt.wrapping_add(1000);
            regs.set_word(0xf0, cnt);
            black_box(probe_set_next_event(&mut t, black_box(100_000)))
        });
    });
    g.bench_function("cnt_ahead", |b| {
        let mut x = 0u32;
        b.iter(|| {
            x = x.wrapping_add(0x9e37_79b9);
            black_box(cnt_ahead(black_box(x), black_box(x ^ 0x5555)))
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
