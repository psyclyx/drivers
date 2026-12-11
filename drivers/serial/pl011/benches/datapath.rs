//! Data-path cost against registers with no device behind them
//! (`ArrayMmio`): one character out (an `FR` load, a `DR` store), one in
//! (an `FR` load, a `DR` load, the flag decode), the interrupt handler's
//! pass (an `RIS` load, an `ICR` store), the baud divisor.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::ArrayMmio;
use hw::amba::{AMBA_CID, PCELL_ID, PERIPH_ID};
use pl011::wire::Divisor;
use pl011::{Config, LineControl, Port};

type Regs = ArrayMmio<1024>;

fn regs() -> Regs {
    let r = Regs::new();
    let id: u32 = 0x0014_1011;
    for i in 0..4 {
        r.set_word(PERIPH_ID + 4 * i, (id >> (8 * i)) & 0xff);
        r.set_word(PCELL_ID + 4 * i, (AMBA_CID >> (8 * i)) & 0xff);
    }
    // TXFE, not TXFF, not RXFE.
    r.set_word(0x18, 1 << 7);
    r
}

#[inline(never)]
pub fn probe_put(port: &Port<&Regs>, b: u8) -> bool {
    port.put(b)
}

fn bench(c: &mut Criterion) {
    let r = regs();
    let mut port = Port::new(
        &r,
        hw::AmbaId::read_from(&r)
            .and_then(|id| Config::for_amba(id, 24_000_000))
            .unwrap(),
    )
    .unwrap();
    port.startup();
    port.set_line(115_200, LineControl::N8_1, false).unwrap();
    r.set_word(0x18, 1 << 7);
    r.set_word(0x00, 0x41);

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));
    g.bench_function("put", |b| {
        b.iter(|| black_box(probe_put(&port, black_box(b'x'))));
    });
    g.bench_function("get", |b| b.iter(|| black_box(port.get())));
    g.bench_function("tx_empty", |b| b.iter(|| black_box(port.tx_empty())));
    g.bench_function("take_irq_rx", |b| {
        r.set_word(0x3c, 0x10);
        b.iter(|| black_box(port.take_irq()));
    });
    g.bench_function("take_irq_none", |b| {
        r.set_word(0x3c, 0);
        b.iter(|| black_box(port.take_irq()));
    });
    g.bench_function("divisor_for_baud", |b| {
        b.iter(|| {
            black_box(Divisor::for_baud(
                black_box(24_000_000),
                black_box(115_200),
                false,
            ))
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
