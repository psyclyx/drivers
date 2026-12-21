//! UART FIFO readiness and HSI2C commands.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_usi::{Config, Controller, Protocol, wire};
use hw::{ArrayMmio, NopHal, hal::block_on};
fn bench(c: &mut Criterion) {
    c.bench_function("usi_auto", |b| {
        b.iter(|| wire::automatic(black_box(32), true, true));
    });
    let mut port = Controller::new(
        ArrayMmio::<64>::new(),
        Config::zumapro(
            Protocol::Uart {
                baud: 115_200,
                flow: false,
                debug: true,
            },
            24_576_000,
        ),
    )
    .unwrap();
    block_on(port.start(&NopHal::new()), || {}).unwrap();
    c.bench_function("usi_put", |b| {
        b.iter(|| port.put(black_box(65)).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
