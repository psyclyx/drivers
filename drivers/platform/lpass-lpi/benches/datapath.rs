//! LPASS GPIO reads and writes.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gpio::Gpio;
use hw::{ArrayMmio, NopHal};
use lpass_lpi::{Config, Controller, Direction, Pad, Pull, Settings};
fn bench(c: &mut Criterion) {
    let mmio = ArrayMmio::<4>::new();
    let pads = [Pad {
        slot: 0,
        functions: 1,
        slew: None,
    }];
    let mut ctl = Controller::new(&mmio, None, Config::new(&pads)).unwrap();
    ctl.start(&NopHal).unwrap();
    ctl.configure(
        0,
        Settings {
            mux: 0,
            pull: Pull::None,
            drive_ma: 4,
            direction: Direction::Output(false),
            slew: None,
        },
    )
    .unwrap();
    c.bench_function("gpio_get", |b| b.iter(|| ctl.get(black_box(0))));
    let mut high = false;
    c.bench_function("gpio_set", |b| {
        b.iter(|| {
            high = !high;
            ctl.set(black_box(0), black_box(high)).unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
