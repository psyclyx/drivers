//! Data-path cost against a register array with no device behind it
//! (`SCIP` reads clear, so every cycle completes on its first look): a
//! 64-byte hardware sequencer read (FADDR, status, go, wait, 16 FIFO
//! reads, status), a 4 KiB read (64 of them), a 64-byte write, and the
//! pure pieces: the control word, the block split, the FIFO packing and
//! the operation match.

#![allow(missing_docs)]

use core::hint::black_box;
use core::pin::pin;
use core::task::Poll;

use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::{ArrayMmio, NopHal};
use intel_spi::regs::HsfstsCtl;
use intel_spi::wire::Dir;
use intel_spi::wire::cycle::{block_len, fifo_word, hw_go};
use intel_spi::wire::ops::{GENERIC_OPS, match_op};
use intel_spi::{Config, Controller, Data, FCycle, Kind, MemOp};

/// The register block (0x200 bytes).
type Regs = ArrayMmio<128>;

fn run<F: core::future::Future>(f: F) -> F::Output {
    match hw::exec::step(pin!(f)) {
        Poll::Ready(v) => v,
        Poll::Pending => unreachable!("NopHal never sleeps"),
    }
}

/// What a reader inspects with `cargo asm`: one FIFO-sized read.
#[inline(never)]
pub fn probe_read64(spi: &mut Controller<&Regs>, buf: &mut [u8; 64]) -> bool {
    run(spi.exec(
        &NopHal::new(),
        MemOp::new(0x0b, 3, Dir::In),
        0x1000,
        Data::In(buf),
    ))
    .is_ok()
}

fn bench(c: &mut Criterion) {
    let regs = Regs::new();
    regs.set_word(0xc4, 0x00d8_2005);
    regs.set_word(0xc8, 0x00d8_2005);
    let mut spi = Controller::new(&regs, Config::platform(Kind::Cnl)).unwrap();
    let hal = NopHal::new();
    let mut g = c.benchmark_group("datapath");

    g.throughput(Throughput::Bytes(64));
    g.bench_function("read_64", |b| {
        let mut buf = [0u8; 64];
        b.iter(|| black_box(probe_read64(&mut spi, &mut buf)));
    });
    g.throughput(Throughput::Bytes(4096));
    g.bench_function("read_4k", |b| {
        let mut buf = [0u8; 4096];
        let op = MemOp::new(0x0b, 3, Dir::In);
        b.iter(|| black_box(run(spi.exec(&hal, op, 0x2000, Data::In(&mut buf))).is_ok()));
    });
    g.throughput(Throughput::Bytes(64));
    g.bench_function("write_64", |b| {
        let data = [0x5au8; 64];
        let op = MemOp::new(0x02, 3, Dir::Out);
        b.iter(|| black_box(run(spi.exec(&hal, op, 0x3000, Data::Out(&data))).is_ok()));
    });
    g.throughput(Throughput::Elements(1));
    g.bench_function("hw_go", |b| {
        b.iter(|| {
            black_box(hw_go(
                black_box(HsfstsCtl(0x8000_e000)),
                FCycle::Read,
                64,
                true,
            ))
        });
    });
    g.bench_function("block_len", |b| {
        b.iter(|| black_box(block_len(black_box(0xfe0), black_box(200))));
    });
    g.bench_function("fifo_word", |b| {
        let d = [1u8; 64];
        b.iter(|| black_box(fifo_word(black_box(&d), black_box(7))));
    });
    g.bench_function("match_op", |b| {
        let op = MemOp::new(0x20, 3, Dir::None);
        b.iter(|| black_box(match_op(GENERIC_OPS, black_box(&op))));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
