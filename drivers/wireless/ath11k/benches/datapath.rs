//! Data-path cost: the SRNG arithmetic, the CE descriptor codecs, the
//! window route, and a Copy Engine send + completion against `ArrayMmio`
//! and `HostDma` under `NopHal` (the target's tail pointer is written
//! back by hand, as the device would).

#![allow(missing_docs)]

use ath11k::ce::{TxPipe, ring_bytes};
use ath11k::hal::CeRing;
use ath11k::srng::{Geometry, SrcRing};
use ath11k::window::{Window, WindowMap};
use ath11k::wire::ce::SrcDesc;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Segment};

/// What a reader inspects with `cargo asm`: one CE send (descriptor
/// store, fence, one doorbell store).
#[inline(never)]
pub fn probe_ce_send(
    p: &mut TxPipe<HostDma<Vec<u8>>>,
    mmio: &ArrayMmio<1024>,
    hal: &NopHal,
    seg: Segment,
) -> u32 {
    p.send(hal, mmio, seg, 1).unwrap_or(0)
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    let geo = Geometry::new(4, 32).unwrap();
    g.bench_function("srng_send_reap", |b| {
        let mut r = SrcRing::new(geo);
        b.iter(|| {
            let p = r.next_reaped();
            let _ = r.set_tp(r.hp());
            black_box((p, r.reap_next()))
        });
    });
    g.bench_function("ce_src_desc_encode", |b| {
        let d = SrcDesc {
            addr: 0x1_0000_1000,
            len: 1500,
            meta: 1,
            byte_swap: false,
            gather: false,
        };
        b.iter(|| black_box(black_box(d).encode()));
    });
    g.bench_function("window_route", |b| {
        let w = Window::new(WindowMap {
            static_map: true,
            umac_base: 0x00a0_0000,
            ce_base: 0x01b8_0000,
            mhi_alias: false,
        });
        b.iter(|| black_box(w.route(black_box(0x01b8_0400))));
    });
    let hal = NopHal::new();
    let mmio = ArrayMmio::<1024>::new();
    let entries = 32;
    let ring = HostDma::new(
        vec![0u8; ring_bytes(CeRing::Src, entries)],
        BusAddr(0x10_0000),
    );
    let mut p = TxPipe::new(ring, 3, entries, 0x900, 2048).unwrap();
    let seg = Segment::new(BusAddr(0x20_0000), 256);
    let empty = p.state();
    g.bench_function("ce_send", |b| {
        b.iter(|| {
            let i = probe_ce_send(&mut p, &mmio, &hal, seg);
            // Back to empty: the indices only (the target's pointer word
            // still reads 0, a valid tail).
            let _ = p.restore(empty);
            black_box(i)
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
