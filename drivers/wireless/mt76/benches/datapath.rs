//! Data-path cost: a two-segment frame pushed, kicked and reclaimed on a
//! `TxRing`, a receive buffer posted and taken on an `RxRing` (both over
//! `ArrayMmio` + `HostDma` + `NopHal`), the pure descriptor and command
//! codecs, and, for scale, a command round trip against the model.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, Mmio, NopHal, Segment};
use mt76::queue::{RxRing, TxRing};
use mt76::regs::RingRegs;
use mt76::wire::desc::{self, Ctrl, Desc};
use mt76::wire::mcu::{self, Cmd};

type Regs = ArrayMmio<64>;
const TX: RingRegs = RingRegs::at(0x40);
const RX: RingRegs = RingRegs::at(0x80);

/// What a reader inspects with `cargo asm`: the transmit doorbell (a
/// fence and one store of `cpu_idx`).
#[inline(never)]
pub fn probe_kick(q: &mut TxRing<&Regs, HostDma<Vec<u8>>>, hal: &NopHal) {
    q.kick(hal);
}

/// One two-segment frame: room check, one descriptor written.
#[inline(never)]
pub fn probe_push(q: &mut TxRing<&Regs, HostDma<Vec<u8>>>, segs: &[Segment; 2]) -> bool {
    q.push(segs).is_ok()
}

/// The `DMA_DONE` check of a receive poll.
#[inline(never)]
pub fn probe_take(q: &mut RxRing<&Regs, HostDma<Vec<u8>>>, hal: &NopHal) -> Option<u32> {
    q.take(hal).map(|f| f.done.len)
}

fn bench(c: &mut Criterion) {
    let regs = Regs::new();
    let hal = NopHal::new();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    let mut tx = TxRing::new(
        HostDma::new(vec![0u8; 256 * 16], BusAddr(0x1000)),
        &regs,
        TX,
        256,
    )
    .unwrap();
    let segs = [
        Segment::new(BusAddr(0x10_0000), 64),
        Segment::new(BusAddr(0x20_0000), 1500),
    ];
    g.bench_function("tx_push_kick_reclaim", |b| {
        b.iter(|| {
            black_box(probe_push(&mut tx, black_box(&segs)));
            probe_kick(&mut tx, &hal);
            // The engine consumed everything queued.
            regs.write(TX.dma_idx, tx.state().tail);
            black_box(tx.reclaim().map(|r| r.count))
        });
    });

    let mut rx = RxRing::new(
        HostDma::new(vec![0u8; 256 * 16], BusAddr(0x8000)),
        &regs,
        RX,
        256,
    )
    .unwrap();
    let buf = Segment::new(BusAddr(0x30_0000), 2048);
    // A posted buffer the engine has not filled: the poll that finds
    // nothing (one sync, one load, the `DMA_DONE` compare).
    rx.post(buf).unwrap();
    g.bench_function("rx_poll_empty", |b| {
        b.iter(|| black_box(probe_take(&mut rx, &hal)));
    });
    g.bench_function("rx_desc_decode", |b| {
        let d = Desc {
            buf0: 0x30_0000,
            ctrl: Ctrl((100 << 16) | (1 << 30) | (1 << 31)),
            buf1: 0,
            info: 0,
        }
        .to_bytes();
        b.iter(|| black_box(desc::rx_done(&Desc::from_bytes(black_box(&d)))));
    });

    g.bench_function("tx_desc_encode", |b| {
        b.iter(|| black_box(desc::tx_desc(black_box(&segs), 0).to_bytes()));
    });
    let mut txd = [0u8; 64];
    g.bench_function("mcu_txd_encode", |b| {
        b.iter(|| black_box(mcu::encode_txd(black_box(Cmd::REG_READ), 3, 8, &mut txd)));
    });
    let ev = [7u8; 64];
    g.bench_function("mcu_event_classify", |b| {
        b.iter(|| {
            black_box(
                mcu::Rxd::decode(black_box(&ev)).map(|r| mcu::classify(mcu::Parse::Mt7921, &r)),
            )
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
