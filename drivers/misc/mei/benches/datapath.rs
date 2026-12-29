//! Data-path cost: the circular-buffer primitives of `link` against a
//! plain `ArrayMmio` (no `Hal`: none of them waits or fences), the pure
//! codecs (header, split rule, HBM decode/encode), and, for scale, a whole
//! echo exchange against the model in halos-sim.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::{ArrayMmio, PciKey};
use mei::Inbound;
use mei::ctrl::{Config, Controller};
use mei::link;
use mei::regs::{H_CSR, Hcsr, ME_CSR_HA, MeCsr};
use mei::wire::hbm::{Message, Request};
use mei::wire::hdr::{MsgHdr, plan_chunk};
use mei_model::{ECHO_UUID, MeiModel, ModelConfig, pci_config};
use sim::{DMA_BASE, Sim};

/// What a reader inspects with `cargo asm`: the free-slot check before a
/// write (one load, pointer arithmetic, a compare).
#[inline(never)]
pub fn probe_hbuf_empty(regs: &ArrayMmio<8>) -> Option<u8> {
    link::hbuf_empty(link::hcsr(regs), 128).ok()
}

/// One 16-byte message into the host buffer: header, four slots, `H_IG`,
/// the ready check.
#[inline(never)]
pub fn probe_write16(regs: &ArrayMmio<8>, data: &[u8; 16]) -> MeCsr {
    link::write_message(regs, MsgHdr::new(3, 1, 16, true), &[], data)
}

fn bench(c: &mut Criterion) {
    let regs = ArrayMmio::<8>::new();
    regs.set_word(H_CSR.offset, Hcsr(128 << 24).0);
    regs.set_word(ME_CSR_HA.offset, MeCsr(128 << 24 | 8 | 4 << 16).0);
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("hbuf_empty", |b| {
        b.iter(|| black_box(probe_hbuf_empty(&regs)));
    });
    let data = [0x5au8; 16];
    g.bench_function("write_16_bytes", |b| {
        b.iter(|| black_box(probe_write16(&regs, black_box(&data))));
    });
    let mut buf = [0u8; 16];
    g.bench_function("read_16_bytes", |b| {
        b.iter(|| {
            link::read_slots(&regs, black_box(&mut buf));
            black_box(link::read_full(link::mecsr(&regs)))
        });
    });
    g.bench_function("plan_chunk", |b| {
        b.iter(|| {
            black_box(plan_chunk(
                black_box(4),
                black_box(1500),
                black_box(128),
                128,
            ))
        });
    });
    let props = Message::decode(&{
        let mut m = [0u8; 28];
        m[0] = 0x85;
        m
    })
    .unwrap();
    let (bytes, n) = props.encode();
    g.bench_function("hbm_decode_props", |b| {
        b.iter(|| black_box(Message::decode(black_box(&bytes[..n]))));
    });
    g.bench_function("hbm_encode_flow_control", |b| {
        b.iter(|| {
            black_box(
                Request::FlowControl {
                    me_addr: black_box(3),
                    host_addr: 1,
                }
                .encode(),
            )
        });
    });
    g.finish();

    // For scale: a 64-byte echo through the model (virtual time; this is
    // the cost of the driver plus the model's firmware).
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let config = Config::for_pci(PciKey::read_from(&pci)).unwrap();
    let sim = Sim::new(MeiModel::new(cfg), DMA_BASE);
    let mut ctrl: Controller<_, 16> = Controller::new(sim.mmio(), config);
    sim.run(ctrl.start(&sim)).unwrap();
    let mut conn = ctrl.open(&ECHO_UUID).unwrap();
    let mut ignore = |_: Inbound<'_>| {};
    sim.run(ctrl.connect(&sim, &mut conn, &mut ignore)).unwrap();
    let msg = [7u8; 64];
    let mut back = [0u8; 64];
    c.bench_function("model/echo_64", |b| {
        b.iter(|| {
            sim.run(ctrl.send(&sim, &mut conn, &msg, &mut ignore))
                .unwrap();
            black_box(
                sim.run(ctrl.recv(&sim, &mut conn, &mut back, &mut ignore))
                    .unwrap(),
            )
        });
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
