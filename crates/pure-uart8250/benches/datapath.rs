//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, fences and the clock are no-ops. What remains is the driver's
//! own work: one `LSR` read plus the `THR` store for a byte; the
//! `tx_loadsz`-deep FIFO fill; one `LSR` read plus the `RX` load for a
//! received byte; the `IIR` read and decode of a poll.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::ArrayMmio;
use pure_uart8250::regs::AccessWidth;
use pure_uart8250::{Config, Controller, PortType};

/// The eight byte registers in two words. `LSR` is byte 5 (word 1, bits
/// 15:8); `IIR` byte 2 (word 0, bits 23:16); `RX` byte 0.
type Mmio = ArrayMmio<2>;

fn controller(m: &Mmio) -> Controller<&Mmio> {
    let cfg = Config::fixed(PortType::Port16550A, 1_843_200, 0, AccessWidth::Byte);
    Controller::new(m, cfg).unwrap()
}

/// What a reader inspects with `cargo asm`: one byte into `THR` after the
/// `THRE` check.
#[inline(never)]
pub fn probe_write_byte(uart: &mut Controller<&Mmio>, byte: u8) -> bool {
    if uart.tx_ready() {
        uart.write_byte(byte);
        true
    } else {
        false
    }
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("write_byte", |b| {
        let m = Mmio::new();
        // LSR = THRE | TEMT forever.
        m.set_word(4, 0x60 << 8);
        let mut uart = controller(&m);
        b.iter(|| black_box(probe_write_byte(&mut uart, black_box(0x55))));
    });

    g.bench_function("write_fifo_16", |b| {
        let m = Mmio::new();
        m.set_word(4, 0x60 << 8);
        let mut uart = controller(&m);
        let data = [0xa5u8; 16];
        b.iter(|| black_box(uart.write_fifo(black_box(&data))));
    });

    g.bench_function("read_byte", |b| {
        let m = Mmio::new();
        // LSR = DR | THRE | TEMT, RX = 0x42.
        m.set_word(4, 0x61 << 8);
        m.set_word(0, 0x42);
        let mut uart = controller(&m);
        b.iter(|| black_box(uart.read_byte()));
    });

    g.bench_function("read_byte_empty", |b| {
        let m = Mmio::new();
        m.set_word(4, 0x60 << 8);
        let mut uart = controller(&m);
        b.iter(|| black_box(uart.read_byte()));
    });

    g.bench_function("poll_irq", |b| {
        let m = Mmio::new();
        // IIR = 0xc4: FIFO enabled, RDI pending.
        m.set_word(0, 0xc4 << 16);
        let uart = controller(&m);
        b.iter(|| black_box(uart.poll_irq()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
