//! USB PCS status and wake, DP drive lookup.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{ArrayMmio, NopHal, hal::block_on};
use qmp_usbdp::{Config, Controller, Drive, Level, Mode, Orientation, Rate, Route, Wake, regs};

fn bench(c: &mut Criterion) {
    let mmio = ArrayMmio::<{ regs::SIZE / 4 }>::new();
    let mut phy = Controller::new(&mmio, Config::new(&[])).unwrap();
    let route = Route {
        mode: Mode::Usb,
        orientation: Orientation::Normal,
    };
    block_on(phy.start(&NopHal, &mut async |_, _| true, route), || {}).unwrap();
    c.bench_function("usb_ready", |b| b.iter(|| black_box(phy.usb_ready())));
    c.bench_function("wake", |b| {
        b.iter(|| black_box(Wake::Receiver).autonomous(black_box(0xa0)));
    });
    let lanes = [Level { swing: 1, pre: 2 }; 4];
    c.bench_function("dp_drive", |b| {
        b.iter(|| Drive::for_lanes(black_box(Rate::Hbr3), black_box(&lanes)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
