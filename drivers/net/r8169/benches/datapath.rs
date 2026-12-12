//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per frame: write one 16-byte descriptor, fence,
//! set `DescOwn | FirstFrag`, fence, one 8-bit `TxPoll` store; one 32-bit
//! load to see `DescOwn` clear, a fence and a 16-byte zeroing to reclaim;
//! one 32-bit load, a fence, a 16-byte descriptor read and the status
//! decode to receive, then a 12-byte write, a fence and a 4-byte `DescOwn`
//! store to re-post.

#![allow(missing_docs, clippy::decimal_bitwise_operands)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Slot};
use r8169::irq::{IrqRegs, decode_events, get_events, irq_mask};
use r8169::rx::{RxOptions, RxQueue};
use r8169::tx::{Segment, TxHandle, TxQueue};
use r8169::wire::tx::{L3, L4};
use r8169::wire::{DESC_SIZE, TxOffload, TxOpts, desc};
use r8169::{Chip, MacVersion};

/// The register file below `0x100` is all the data path touches.
type BenchHal = NopHal;

/// Linux's ring size (`NUM_TX_DESC`/`NUM_RX_DESC`).
const RING: u32 = 256;

fn tx_queue() -> TxQueue<HostDma<Vec<u8>>, ArrayMmio<0x40>> {
    let buf = HostDma::new(vec![0u8; RING as usize * DESC_SIZE], BusAddr(0x10_0000));
    TxQueue::new(buf, ArrayMmio::new(), RING, Chip::of(MacVersion::V46)).unwrap()
}

fn rx_queue() -> RxQueue<HostDma<Vec<u8>>> {
    let buf = HostDma::new(
        vec![0u8; RxQueue::<HostDma<Vec<u8>>>::bytes(RING)],
        BusAddr(0x20_0000),
    );
    RxQueue::new(buf, RING, RxOptions::default()).unwrap()
}

/// What a reader inspects with `cargo asm`: one frame, one doorbell.
#[inline(never)]
pub fn probe_transmit(
    tx: &mut TxQueue<HostDma<Vec<u8>>, ArrayMmio<0x40>>,
    hal: &BenchHal,
    seg: Segment,
) -> Option<TxHandle> {
    tx.transmit(hal, core::iter::once(seg), TxOpts::default())
        .ok()
}

/// A fake transmitter: clears `DescOwn` on every descriptor of a handle.
#[inline(always)]
fn complete_tx(tx: &mut TxQueue<HostDma<Vec<u8>>, ArrayMmio<0x40>>, h: &TxHandle) {
    let mut s = h.first.0;
    for _ in 0..h.count {
        let off = s as usize * DESC_SIZE + 3;
        tx.buffer_mut().bytes_mut()[off] &= !0x80;
        s = (s + 1) % RING;
    }
}

/// A fake receiver: writes back a completed 1518-byte frame at `slot`.
#[inline(always)]
fn complete_rx(rx: &mut RxQueue<HostDma<Vec<u8>>>, slot: u32) {
    let eor = if slot == RING - 1 { desc::EOR } else { 0 };
    let opts1 = desc::FS | desc::LS | eor | (1 << 17) | 1518;
    let off = slot as usize * DESC_SIZE;
    rx.buffer_mut().bytes_mut()[off..off + 4].copy_from_slice(&opts1.to_le_bytes());
}

fn bench(c: &mut Criterion) {
    let hal = BenchHal::new();
    let seg = Segment::new(BusAddr(0x30_0000), 1514);

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("tx_enqueue_kick", |b| {
        let mut tx = tx_queue();
        b.iter(|| {
            if tx.free() < 2 {
                tx.reset();
            }
            black_box(probe_transmit(&mut tx, &hal, black_box(seg)))
        });
    });

    g.bench_function("tx_enqueue_kick_csum_vlan", |b| {
        let mut tx = tx_queue();
        let opts = TxOpts::new(
            TxOffload::Checksum {
                l3: L3::Ipv4,
                l4: L4::Tcp,
                transport_offset: 34,
            },
            Some(100),
            true,
        )
        .unwrap();
        b.iter(|| {
            if tx.free() < 2 {
                tx.reset();
            }
            black_box(
                tx.transmit(&hal, core::iter::once(black_box(seg)), opts)
                    .ok(),
            )
        });
    });

    g.bench_function("tx_transmit_reclaim", |b| {
        let mut tx = tx_queue();
        b.iter(|| {
            let h = tx
                .transmit(&hal, core::iter::once(seg), TxOpts::default())
                .unwrap();
            complete_tx(&mut tx, &h);
            black_box(tx.reclaim(&hal, &h))
        });
    });

    g.bench_function("tx_reclaim_pending", |b| {
        let mut tx = tx_queue();
        let h = tx
            .transmit(&hal, core::iter::once(seg), TxOpts::default())
            .unwrap();
        b.iter(|| black_box(!tx.reclaim(&hal, &h)));
    });

    g.bench_function("rx_receive_repost", |b| {
        let mut rx = rx_queue();
        let bufs: Vec<BusAddr> = (0..RING)
            .map(|i| BusAddr(0x40_0000 + u64::from(i) * 0x4000))
            .collect();
        rx.fill(&hal, bufs.iter().copied());
        b.iter(|| {
            let slot = rx.cur().0;
            complete_rx(&mut rx, slot);
            let n = match rx.receive(&hal) {
                Some(r) => {
                    rx.post(&hal, r.slot, bufs[r.slot.0 as usize]);
                    r.status & 0x3fff
                }
                None => 0,
            };
            black_box(n)
        });
    });

    g.bench_function("rx_poll_empty", |b| {
        let mut rx = rx_queue();
        rx.fill(
            &hal,
            (0..RING).map(|i| BusAddr(0x40_0000 + u64::from(i) * 0x4000)),
        );
        b.iter(|| black_box(rx.receive(&hal).is_none()));
    });

    g.bench_function("irq_status_decode", |b| {
        let regs = ArrayMmio::<0x40>::new();
        let mask = irq_mask(Chip::of(MacVersion::V46), 1, 1);
        b.iter(|| {
            let s = get_events(&regs, IrqRegs::Legacy16);
            black_box(decode_events(s, mask, false))
        });
    });

    g.finish();
    let _ = Slot(0);
}

criterion_group!(benches, bench);
criterion_main!(benches);
