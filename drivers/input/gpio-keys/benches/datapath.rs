//! Immediate edge processing and wake selection.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_pinctrl::{Controller as Pins, Group};
use gpio::Line;
use gpio_keys::{Button, Config, Controller, Wake};
use hw::testing::ZeroMmio;
use hw::{Instant, NopHal, hal::block_on};
fn bench(c: &mut Criterion) {
    let mut pins = Pins::new(ZeroMmio, Group::Alive);
    let pin = Group::Alive.pin(0, 0).unwrap();
    let mut keys = Controller::new(Config {
        buttons: [Button::key(
            Line {
                pin,
                active_low: true,
            },
            7,
        )],
    })
    .unwrap();
    block_on(
        keys.start(&mut gpio::input::Local(&mut pins), &mut (), &NopHal),
        || panic!(),
    )
    .unwrap();
    c.bench_function("gpio-keys/edge", |b| {
        b.iter(|| black_box(keys.on_irq(0, black_box(Instant::ZERO)).unwrap()));
    });
    c.bench_function("gpio-keys/wake", |b| {
        b.iter(|| black_box(Wake::Assert).trigger(black_box(true)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
