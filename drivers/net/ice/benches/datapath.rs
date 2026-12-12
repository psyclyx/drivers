//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per frame: one 16-byte data descriptor with
//! `EOP|RS`, a fence, one `QTX_COMM_DBELL` store; one byte load to see
//! `DTYPE_DESC_DONE` and a head advance to reclaim; one 16-bit load of
//! `status_error0`, a 32-byte write-back read and decode to receive, then a
//! read-format write and one `QRX_TAIL` store to re-post.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal};
use ice::rx::{Rx, RxOptions, RxQueue};
use ice::tx::{Segment, TxFlags, TxHandle, TxQueue};
use ice::wire::desc::{DTYPE_DESC_DONE, RX_DESC_SIZE, RxStatus0, RxWriteback, TX_DESC_SIZE};

/// BAR0 up to `QTX_COMM_DBELL(0)` (`QRX_TAIL(0)` lies below it).
type Regs = ArrayMmio<{ 0x002C_0000 / 4 + 1 }>;
type Dma = HostDma<Vec<u8>>;

const RING: u32 = 1024;

fn tx_queue(bar: &Regs) -> TxQueue<&Regs, Dma> {
    let buf = HostDma::new(vec![0u8; RING as usize * TX_DESC_SIZE], BusAddr(0x10_0000));
    TxQueue::new(buf, bar, 0, RING, 8160).unwrap()
}

fn rx_queue(bar: &Regs) -> RxQueue<&Regs, Dma> {
    let buf = HostDma::new(vec![0u8; RING as usize * RX_DESC_SIZE], BusAddr(0x20_0000));
    RxQueue::new(buf, bar, 0, RING, 8160, RxOptions::default()).unwrap()
}

/// What a reader inspects with `cargo asm`: one frame, one doorbell.
#[inline(never)]
pub fn probe_transmit(
    tx: &mut TxQueue<&Regs, Dma>,
    hal: &NopHal,
    seg: Segment,
) -> Option<TxHandle> {
    tx.transmit(hal, core::iter::once(seg), TxFlags::default())
        .ok()
}

/// What a reader inspects with `cargo asm`: the completion poll.
#[inline(never)]
pub fn probe_receive(rx: &mut RxQueue<&Regs, Dma>, hal: &NopHal) -> Option<Rx> {
    rx.receive(hal)
}

/// A fake transmitter: the done type on the last descriptor of a handle.
#[inline(always)]
fn complete_tx(tx: &mut TxQueue<&Regs, Dma>, h: &TxHandle) {
    let off = h.last.offset(TX_DESC_SIZE) + 8;
    tx.buffer_mut().bytes_mut()[off] |= DTYPE_DESC_DONE as u8;
}

/// A fake receiver: a flexible write-back at `slot`.
#[inline(always)]
fn complete_rx(rx: &mut RxQueue<&Regs, Dma>, slot: u32, len: u16) {
    let wb = RxWriteback {
        rxdid: 2,
        ptype: 24,
        pkt_len: len,
        status0: RxStatus0(0)
            .with(RxStatus0::DD, 1)
            .with(RxStatus0::EOF, 1)
            .with(RxStatus0::L3L4P, 1),
        l2tag1: 0,
        rss_hash: 0xdead_beef,
    }
    .encode();
    let off = slot as usize * RX_DESC_SIZE;
    rx.buffer_mut().bytes_mut()[off..off + RX_DESC_SIZE].copy_from_slice(&wb);
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let bar: Box<Regs> = Box::default();
    let seg = Segment::new(BusAddr(0x30_0000), 1514);
    let mut g = c.benchmark_group("ice");
    g.throughput(Throughput::Elements(1));

    let mut tx = tx_queue(&bar);
    g.bench_function("transmit+reclaim", |b| {
        b.iter(|| {
            let h = probe_transmit(&mut tx, &hal, black_box(seg)).unwrap();
            complete_tx(&mut tx, &h);
            assert!(tx.reclaim(&hal, &h));
        });
    });

    let mut rx = rx_queue(&bar);
    let addrs: Vec<BusAddr> = (0..u64::from(RING))
        .map(|i| BusAddr(0x40_0000 + i * 2048))
        .collect();
    rx.refill(addrs.iter().copied());
    rx.ring_doorbell(&hal);
    g.bench_function("receive+repost", |b| {
        b.iter(|| {
            let slot = rx.head().0;
            complete_rx(&mut rx, slot, 1514);
            let Some(Rx::Frame(f)) = probe_receive(&mut rx, &hal) else {
                panic!("no frame")
            };
            assert!(rx.post(addrs[f.slot.0 as usize]));
            rx.ring_doorbell(&hal);
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
