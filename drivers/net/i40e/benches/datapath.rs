//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per frame: one 16-byte data descriptor, a
//! fence and one `QTX_TAIL` store; one 32-bit load of the head write-back
//! word to reclaim; one 64-bit load of `status_error_len`, the write-back
//! decode, a read-format write and one `QRX_TAIL` store to receive and
//! re-post. Also the HMC context codec.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal};
use i40e::rx::{Rx, RxOptions, RxQueue};
use i40e::tx::{Segment, TxFlags, TxHandle, TxQueue, ring_bytes};
use i40e::wire::hmc::{RxqContext, TxqContext};
use i40e::wire::rx::{RxStatus, RxWriteback};

/// BAR0 through `QRX_TAIL(0)` (0x128000).
type Regs = ArrayMmio<0x4_A010>;
type Dma = HostDma<Vec<u8>>;

const RING: u32 = 1024;

fn tx_queue(regs: &Regs) -> TxQueue<&Regs, Dma> {
    let buf = HostDma::new(vec![0u8; ring_bytes(RING)], BusAddr(0x10_0000));
    TxQueue::new(buf, regs, 0, RING, 4096).unwrap()
}

fn rx_queue(regs: &Regs) -> RxQueue<&Regs, Dma> {
    let buf = HostDma::new(vec![0u8; RING as usize * 16], BusAddr(0x20_0000));
    RxQueue::new(buf, regs, 0, RING, 4096, RxOptions::default()).unwrap()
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

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let regs = Box::new(Regs::new());
    let mut g = c.benchmark_group("i40e");
    g.throughput(Throughput::Elements(1));

    let mut tx = tx_queue(&regs);
    let seg = Segment::new(BusAddr(0x80_0000), 1514);
    g.bench_function("transmit+reclaim", |b| {
        b.iter(|| {
            let h = probe_transmit(&mut tx, &hal, black_box(seg)).unwrap();
            // A fake device: the head moves past the frame.
            let head = (h.last.0 + 1) % RING;
            tx.buffer_mut().bytes_mut()[RING as usize * 16..RING as usize * 16 + 4]
                .copy_from_slice(&head.to_le_bytes());
            assert!(tx.reclaim(&hal, &h));
        });
    });

    let mut rx = rx_queue(&regs);
    rx.refill((0..RING - 1).map(|i| BusAddr(0x100_0000 + u64::from(i) * 2048)));
    rx.ring_doorbell(&hal);
    let wb = RxWriteback {
        status: RxStatus(0).with(RxStatus::DD, 1).with(RxStatus::EOF, 1),
        length: 1514,
        ..RxWriteback::default()
    }
    .encode();
    g.bench_function("receive+repost", |b| {
        b.iter(|| {
            let slot = rx.state().head as usize;
            rx.buffer_mut().bytes_mut()[slot * 16..slot * 16 + 16].copy_from_slice(&wb);
            let r = probe_receive(&mut rx, &hal).unwrap();
            assert!(rx.post(BusAddr(0x100_0000 + r.slot().0 as u64 * 2048)));
            rx.ring_doorbell(&hal);
        });
    });

    g.bench_function("hmc_tx_context_encode", |b| {
        let c = TxqContext {
            new_context: true,
            base: 0x1234_5678,
            qlen: 512,
            head_wb_ena: true,
            head_wb_addr: 0xdead_beef_0000,
            rdylist: 0x21,
            ..TxqContext::default()
        };
        b.iter(|| black_box(black_box(c).encode()));
    });
    g.bench_function("hmc_rx_context_encode", |b| {
        let c = RxqContext {
            base: 0x1234_5678,
            qlen: 512,
            dbuff: 16,
            rxmax: 9728,
            crcstrip: true,
            prefena: true,
            ..RxqContext::default()
        };
        b.iter(|| black_box(black_box(c).encode()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
