//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per frame: write one 16-byte legacy descriptor
//! (or a context descriptor plus a data descriptor), fence, one 32-bit
//! `TDT` store; one byte load to see `DD` and a head advance to reclaim;
//! one 32-bit load of the extended status, a 16-byte descriptor read and
//! the status/error decode to receive, then a 16-byte read-format write
//! and one `RDT` store to re-post.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_e1000e::rx::{Rx, RxOptions, RxQueue};
use pure_e1000e::tx::{Offload, Segment, TxFlags, TxHandle, TxQueue};
use pure_e1000e::wire::DESC_SIZE;
use pure_e1000e::wire::rx::{RxErrors, RxExtStatus, RxExtWriteback, RxStatus};
use pure_e1000e::wire::tx::{STATUS_OFFSET, TxStatus};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, NopHal};

/// BAR0 is 128 KiB; the queue registers end below 0x4000.
type BenchHal = NopHal<ArrayMmio<0x1000>, HostDma<Vec<u8>>>;

const RING: u32 = 1024;

fn tx_queue() -> TxQueue<BenchHal> {
    let buf = HostDma::new(vec![0u8; RING as usize * DESC_SIZE], BusAddr(0x10_0000));
    TxQueue::new(buf, ArrayMmio::new(), 0, RING).unwrap()
}

fn rx_queue() -> RxQueue<BenchHal> {
    let buf = HostDma::new(vec![0u8; RING as usize * DESC_SIZE], BusAddr(0x20_0000));
    RxQueue::new(buf, ArrayMmio::new(), 0, RING, RxOptions::default()).unwrap()
}

/// What a reader inspects with `cargo asm`: one frame, one doorbell.
#[inline(never)]
pub fn probe_transmit(
    tx: &mut TxQueue<BenchHal>,
    hal: &BenchHal,
    seg: Segment,
) -> Option<TxHandle> {
    tx.transmit(hal, core::iter::once(seg), TxFlags::default())
        .ok()
}

/// A fake transmitter: sets `DD` on the last descriptor of a handle.
#[inline(always)]
fn complete_tx(tx: &mut TxQueue<BenchHal>, h: &TxHandle) {
    let off = h.last.offset(DESC_SIZE) + STATUS_OFFSET;
    let b = tx.buffer_mut().bytes_mut();
    b[off] |= TxStatus(0).with(TxStatus::DD, 1).0;
}

/// A fake receiver: writes back an extended descriptor at `slot` with `len`.
#[inline(always)]
fn complete_rx(rx: &mut RxQueue<BenchHal>, slot: u32, len: u16) {
    let wb = RxExtWriteback {
        mrq: 0,
        rss: 0,
        status_error: RxExtStatus::from_parts(
            RxStatus(0).with(RxStatus::DD, 1).with(RxStatus::EOP, 1),
            RxErrors(0),
        ),
        length: len,
        vlan: 0,
    }
    .encode();
    let off = slot as usize * DESC_SIZE;
    rx.buffer_mut().bytes_mut()[off..off + DESC_SIZE].copy_from_slice(&wb);
}

fn bench(c: &mut Criterion) {
    let hal = BenchHal::new();
    let seg = Segment::new(BusAddr(0x30_0000), 1514);

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("tx_enqueue_kick", |b| {
        let mut tx = tx_queue();
        b.iter(|| {
            if tx.free() < 4 {
                tx.reset();
            }
            black_box(probe_transmit(&mut tx, &hal, black_box(seg)))
        });
    });

    g.bench_function("tx_enqueue_kick_csum", |b| {
        let mut tx = tx_queue();
        let flags = TxFlags {
            offload: Offload::Checksum {
                start: 34,
                offset: 16,
                tcp: true,
            },
            ..TxFlags::default()
        };
        b.iter(|| {
            if tx.free() < 5 {
                tx.reset();
            }
            black_box(
                tx.transmit(&hal, core::iter::once(black_box(seg)), flags)
                    .ok(),
            )
        });
    });

    g.bench_function("tx_transmit_reclaim", |b| {
        let mut tx = tx_queue();
        b.iter(|| {
            let h = tx
                .transmit(&hal, core::iter::once(seg), TxFlags::default())
                .unwrap();
            complete_tx(&mut tx, &h);
            black_box(tx.reclaim(&hal, &h).is_some())
        });
    });

    g.bench_function("tx_reclaim_pending", |b| {
        let mut tx = tx_queue();
        let h = tx
            .transmit(&hal, core::iter::once(seg), TxFlags::default())
            .unwrap();
        b.iter(|| black_box(tx.reclaim(&hal, &h).is_none()));
    });

    g.bench_function("rx_receive_repost", |b| {
        let mut rx = rx_queue();
        let bufs: Vec<BusAddr> = (0..RING - 1)
            .map(|i| BusAddr(0x40_0000 + u64::from(i) * 2048))
            .collect();
        rx.refill(bufs.iter().copied());
        rx.ring_doorbell(&hal).unwrap();
        let mut next = 0u32;
        b.iter(|| {
            complete_rx(&mut rx, next, 1514);
            next = (next + 1) % RING;
            let got = rx.receive(&hal);
            let n = match got {
                Some(Rx::Frame(f)) => {
                    rx.post(bufs[f.slot.0 as usize % bufs.len()]);
                    rx.ring_doorbell(&hal).unwrap();
                    usize::from(f.len)
                }
                _ => 0,
            };
            black_box(n)
        });
    });

    g.bench_function("rx_poll_empty", |b| {
        let mut rx = rx_queue();
        rx.refill((0..8).map(|i| BusAddr(0x40_0000 + i * 2048)));
        b.iter(|| black_box(rx.receive(&hal).is_none()));
    });

    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
