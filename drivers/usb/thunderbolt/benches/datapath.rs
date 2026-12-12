//! Data-path cost: a ring post and notify, a completion poll, against
//! `ArrayMmio`/`HostDma` and `NopHal`; the pure codecs (frame encode and
//! decode with the checksum, answer matching, the hop entry); and, for
//! scale, a configuration read round trip through the model.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Segment};
use sim::{DMA_BASE, Sim};
use thunderbolt::ctl::{Ctl, DESC_BYTES, FRAMES_BYTES};
use thunderbolt::ctrl::{Config, Controller};
use thunderbolt::ring::{Dir, Ring};
use thunderbolt::wire::Route;
use thunderbolt::wire::config::Hop;
use thunderbolt::wire::ctl::{self, Address, Header, Packet, PkgType, Request, Space};
use thunderbolt_model::{ModelConfig, ThunderboltModel, pci_config};

type Regs = ArrayMmio<0x2100>;

/// What a reader inspects with `cargo asm`: one TX descriptor posted and
/// the producer index stored (a 16-byte copy, a fence, one store).
#[inline(never)]
pub fn probe_send(r: &mut Ring<&Regs, HostDma<[u8; 256]>>, hal: &NopHal) -> bool {
    let ok = r.send(hal, Segment::new(BusAddr(0x9000), 20), 2, 2).is_ok();
    // Keep the ring from filling: the device "completes" nothing here,
    // so rewind between iterations.
    r.rewind();
    ok
}

/// A completion poll on an empty head: one descriptor load and a test.
#[inline(never)]
pub fn probe_poll(r: &mut Ring<&Regs, HostDma<[u8; 256]>>, hal: &NopHal) -> bool {
    r.poll(hal).is_some()
}

fn rings(c: &mut Criterion) {
    let regs = Regs::new();
    let hal = NopHal::new();
    let mut tx = Ring::new(
        &regs,
        1,
        Dir::Tx,
        HostDma::new([0u8; 256], BusAddr(0x1000)),
        16,
        true,
    )
    .unwrap();
    c.bench_function("ring_send", |b| {
        b.iter(|| black_box(probe_send(&mut tx, &hal)));
    });
    let mut rx = Ring::new(
        &regs,
        1,
        Dir::Rx,
        HostDma::new([0u8; 256], BusAddr(0x2000)),
        16,
        true,
    )
    .unwrap();
    let _ = rx.send(&hal, Segment::new(BusAddr(0xa000), 256), 0, 0);
    c.bench_function("ring_poll_empty", |b| {
        b.iter(|| black_box(probe_poll(&mut rx, &hal)));
    });
}

fn codecs(c: &mut Criterion) {
    let route = Route::new(0x0301).unwrap();
    let addr = Address::new(Space::Port, 3, 0x10, 8).unwrap();
    let mut g = c.benchmark_group("wire");
    g.throughput(Throughput::Bytes(48));
    g.bench_function("encode_read_answer", |b| {
        let mut words = [0u32; 11];
        words[..2].copy_from_slice(&Header::reply(route).encode());
        words[2] = addr.encode();
        let mut out = [0u8; ctl::FRAME_SIZE];
        b.iter(|| black_box(ctl::encode(black_box(&words), &mut out)));
    });
    let mut words = [0u32; 11];
    words[..2].copy_from_slice(&Header::reply(route).encode());
    words[2] = addr.encode();
    let mut frame = [0u8; ctl::FRAME_SIZE];
    let len = ctl::encode(&words, &mut frame).unwrap();
    g.bench_function("decode_and_match", |b| {
        let expect = Request::Read { route, addr }.expect().unwrap();
        b.iter(|| {
            let p: Packet = ctl::decode(black_box(&frame[..len]), PkgType::Read as u8).unwrap();
            black_box(expect.answer(&p))
        });
    });
    g.finish();
    c.bench_function("hop_encode_decode", |b| {
        b.iter(|| black_box(Hop::decode(black_box([0x8000_0808, 0x0300_0301])).encode()));
    });
}

fn round_trip(c: &mut Criterion) {
    let cfg = ModelConfig::default();
    let config = Config::for_pci(hw::PciKey::read_from(&pci_config(&cfg))).unwrap();
    let sim = Sim::new(ThunderboltModel::new(cfg), DMA_BASE);
    let mut nhi = Controller::new(sim.mmio(), config).unwrap();
    sim.run(nhi.reset(&sim)).unwrap();
    let mut ch = Ctl::new(
        sim.mmio(),
        sim.alloc(DESC_BYTES, 4096),
        sim.alloc(DESC_BYTES, 4096),
        sim.alloc(FRAMES_BYTES, 4096),
        &config,
    )
    .unwrap();
    ch.start(&sim, &mut nhi).unwrap();
    c.bench_function("config_read_5_dwords_model", |b| {
        let mut buf = [0u32; 5];
        b.iter(|| {
            sim.run(ch.read(&sim, Route::ROOT, Space::Switch, 0, 0, &mut buf))
                .unwrap()
        });
    });
}

criterion_group!(benches, rings, codecs, round_trip);
criterion_main!(benches);
