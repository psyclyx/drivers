//! UTMI trim calculation, line comparators and PLL read on a register array.
#![allow(missing_docs)]
use core::{hint::black_box, time::Duration};
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{ArrayMmio, NopHal, hal::block_on};
use qusb2::{Config, Controller, Inputs, Line, Role, Timeouts, Trim, regs};

fn bench(c: &mut Criterion) {
    let mmio = ArrayMmio::<{ regs::SIZE / 4 }>::new();
    mmio.set_word(regs::PLL_COMMON_STATUS_ONE.offset, 1);
    let cfg = Config {
        timeouts: Timeouts {
            reset: Duration::ZERO,
            settle: Duration::ZERO,
            ..Timeouts::LINUX
        },
        ..Config::new(&[])
    };
    let mut phy = Controller::new(&mmio, cfg).unwrap();
    block_on(
        phy.start(
            &NopHal,
            &mut async |_, _| true,
            Role::Device,
            Inputs::default(),
        ),
        || {},
    )
    .unwrap();
    c.bench_function("pll_status", |b| b.iter(|| black_box(phy.ready())));
    c.bench_function("wake", |b| b.iter(|| black_box(Line::LowSpeed).wake_mask()));
    c.bench_function("efuse", |b| {
        b.iter(|| {
            Trim::from_efuse(black_box(0x2575), 3, 4)
                .unwrap()
                .apply(black_box(0x1c))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
