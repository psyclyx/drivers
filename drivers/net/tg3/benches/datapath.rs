//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences are no-ops. What remains is the
//! driver's own work per frame: one 16-byte send BD and the producer
//! mailbox store; the status block snapshot (an 80-byte sync, a tag read, a
//! fence, four index loads); completion (window arithmetic); a 32-byte
//! return BD read, the standard BD's address, the verdict; a 32-byte
//! standard BD write and the two mailbox stores of a receive pass.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal};
use tg3::chip::{Asic, Chip, ChipRevId, info};
use tg3::rx::RxQueue;
use tg3::status::StatusBlock;
use tg3::tx::{Segment, TxHandle, TxQueue};
use tg3::wire::TxOpts;
use tg3::wire::rx::{RXD_SIZE, RetBd, flag, opaque};
use tg3::wire::status::HW_STATUS_SIZE;

type D = HostDma<Vec<u8>>;
/// The mailboxes the data path writes sit below `0x400`.
type Regs = ArrayMmio<0x100>;

fn chip() -> Chip {
    Chip::of(ChipRevId(0x0572_0100), info(Asic::A5720))
}

fn tx_queue() -> TxQueue<D, Regs> {
    let buf = D::new(vec![0u8; TxQueue::<D, Regs>::BYTES], BusAddr(0x10_0000));
    TxQueue::new(buf, ArrayMmio::new(), chip().tx_caps(1500), 511).unwrap()
}

fn rx_queue() -> RxQueue<D, Regs> {
    let r = chip().rings;
    let std = D::new(
        vec![0u8; RxQueue::<D, Regs>::std_bytes(r.std)],
        BusAddr(0x20_0000),
    );
    let ret = D::new(
        vec![0u8; RxQueue::<D, Regs>::ret_bytes(r.ret)],
        BusAddr(0x40_0000),
    );
    RxQueue::new(std, ret, ArrayMmio::new(), r, r.std).unwrap()
}

/// What a reader inspects with `cargo asm`: one frame, one mailbox store.
#[inline(never)]
pub fn probe_transmit(tx: &mut TxQueue<D, Regs>, hal: &NopHal, seg: Segment) -> Option<TxHandle> {
    tx.transmit(hal, core::iter::once(seg), TxOpts::default())
        .ok()
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let seg = Segment::new(BusAddr(0x30_0000), 1514);
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("tx_transmit", |b| {
        let mut tx = tx_queue();
        b.iter(|| {
            let h = probe_transmit(&mut tx, &hal, black_box(seg)).unwrap();
            let next = (h.first.0 + h.count) % 512;
            black_box(tx.complete(next as u16));
        });
    });

    g.bench_function("status_read", |b| {
        let buf = D::new(vec![0u8; HW_STATUS_SIZE], BusAddr(0x50_0000));
        let sb = StatusBlock::new(buf).unwrap();
        b.iter(|| black_box(sb.read(&hal)));
    });

    g.bench_function("rx_receive_post", |b| {
        let mut rx = rx_queue();
        let n = rx.fill((0..200u64).map(|i| BusAddr(0x100_0000 + i * 2048)));
        assert_eq!(n, 200);
        let ret_size = rx.ret_size();
        let mut prod = 0u32;
        b.iter(|| {
            // A fake chip: one return BD naming the head buffer.
            let slot = rx.state().0;
            let bd = RetBd {
                addr: 0,
                idx_len: 1518,
                type_flags: flag::END,
                ip_tcp_csum: 0,
                err_vlan: 0,
                opaque: opaque::RING_STD | slot,
            };
            rx.ret_buffer_mut()
                .write_bytes(prod as usize * RXD_SIZE, &bd.encode());
            prod = (prod + 1) % ret_size;
            if let Some(tg3::Rx::Frame { addr, .. }) = rx.receive(&hal, prod as u16) {
                rx.post(&hal, black_box(addr));
            }
            rx.finish(&hal);
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
