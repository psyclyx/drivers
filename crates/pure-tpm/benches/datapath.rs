//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, fences and the clock are no-ops. What remains is the driver's
//! own work: a `TPM_STS` read and decode, a burst-count read, 32 bytes
//! pushed through the TIS FIFO (32 byte stores) or copied into the CRB
//! command buffer (8 dword stores), header encode/decode, response-code
//! decode, the duration table lookup.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::ArrayMmio;
use pure_tpm::crb::{Crb, CrbLayout, StartMethod};
use pure_tpm::tis::Tis;
use pure_tpm::wire::header::{Header, cc, st};
use pure_tpm::wire::rc::Rc;
use pure_tpm::wire::{cmd, ordinal_duration};

/// TIS registers for locality 0 end below 0x1000; CRB fits in 0x1000.
type Regs = ArrayMmio<0x400>;

/// What a reader inspects with `cargo asm`: one status read and decode.
#[inline(never)]
pub fn probe_status(tis: &Tis<&Regs>) -> u8 {
    tis.status()
}

fn bench(c: &mut Criterion) {
    let regs = Regs::new();
    let tis = Tis::new(&regs);
    regs.set_word(0x18, 0x0000_4080); // valid, burst 64
    let crb = Crb::new(
        &regs,
        CrbLayout::canonical(0x300),
        StartMethod::CommandBuffer,
        false,
    );
    let payload = [0xa5u8; 32];
    let mut out = [0u8; 32];

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("tis_status_read", |b| {
        b.iter(|| black_box(probe_status(black_box(&tis))));
    });
    g.bench_function("tis_burst_count_read", |b| {
        b.iter(|| black_box(tis.burst_count_now()));
    });
    g.bench_function("tis_fifo_write_32", |b| {
        b.iter(|| tis.write_fifo(black_box(&payload)));
    });
    g.bench_function("tis_fifo_read_32", |b| {
        b.iter(|| {
            tis.read_fifo(&mut out);
            black_box(out[0])
        });
    });
    g.bench_function("crb_copy_to_cmd_32", |b| {
        b.iter(|| crb.copy_to_cmd(black_box(&payload)));
    });
    g.bench_function("crb_status_read", |b| {
        b.iter(|| black_box(crb.status()));
    });
    g.bench_function("header_encode_decode", |b| {
        b.iter(|| {
            let h = Header::new(st::NO_SESSIONS, black_box(22), cc::GET_CAPABILITY);
            black_box(Header::from_bytes(h.to_bytes()))
        });
    });
    g.bench_function("rc_decode", |b| {
        b.iter(|| {
            let rc = Rc(black_box(0x01c3));
            black_box((rc.value(), rc.is_retryable(cc::GET_RANDOM)))
        });
    });
    g.bench_function("ordinal_duration", |b| {
        b.iter(|| black_box(ordinal_duration(black_box(cc::PCR_EXTEND))));
    });
    g.bench_function("cmd_pcr_read_encode", |b| {
        let mut buf = [0u8; 32];
        b.iter(|| black_box(cmd::pcr_read(&mut buf, black_box(7), pure_tpm::Alg::SHA256).unwrap()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
