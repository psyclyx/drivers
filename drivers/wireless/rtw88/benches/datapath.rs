//! Data-path cost against `NopHal` + `ArrayMmio` + `HostDma`: a frame
//! queued, kicked and reclaimed on a TX queue, an H2C packet on the H2C
//! queue, an RX buffer looked at, released and published, the interrupt
//! read, and the pure codecs (ring arithmetic, TX/RX descriptors, e-fuse
//! replay, firmware header).

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Segment};
use realtek::ring::BdIndex;
use rtw88::chip::Wcpu;
use rtw88::irq::{IrqHandle, Masks};
use rtw88::queue::TxQueue;
use rtw88::wire::efuse::logical_map;
use rtw88::wire::fw::FwImage;
use rtw88::wire::h2c;
use rtw88::wire::rxdesc::{RX_BUF_SIZE, RxDesc};
use rtw88::wire::txdesc::TxDesc;
use rtw88::{RxNext, RxRing, TxRing};

type Regs = ArrayMmio<{ 0x1400 / 4 }>;
type Buf = HostDma<Vec<u8>>;

/// What a reader inspects with `cargo asm`: the ring's room check.
#[inline(never)]
pub fn probe_tx_avail(r: &BdIndex) -> u16 {
    r.tx_avail()
}

/// The device index from an index register value, and the count consumed.
#[inline(never)]
pub fn probe_tx_recalc(r: &mut BdIndex, reg: u32) -> Option<u16> {
    r.tx_recalc(reg)
}

fn dma(len: usize, at: u64) -> Buf {
    HostDma::new(vec![0u8; len], BusAddr(at))
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let regs = Regs::new();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    let mut tx: TxRing<Buf, &Regs> = TxRing::new(
        &regs,
        TxQueue::Be,
        48,
        dma(256 * 16, 0x10_0000),
        dma(256 * 48, 0x20_0000),
        256,
        48,
    )
    .unwrap();
    let desc = TxDesc {
        tx_pkt_size: 1500,
        offset: 48,
        ls: true,
        ..TxDesc::default()
    };
    let frame = Segment::new(BusAddr(0x80_0000), 1500);
    g.bench_function("transmit + kick + reclaim", |b| {
        b.iter(|| {
            tx.transmit(black_box(&desc), frame).unwrap();
            tx.kick(&hal);
            // The device consumed it: its index is the host's.
            regs.set_word(TxQueue::Be.idx().unwrap(), u32::from(tx.index().wp()) << 16);
            black_box(tx.reclaim().unwrap());
        });
    });

    let mut h2cq: TxRing<Buf, &Regs> = TxRing::new(
        &regs,
        TxQueue::H2c,
        48,
        dma(64 * 16, 0x30_0000),
        dma(64 * 80, 0x40_0000),
        64,
        80,
    )
    .unwrap();
    let pkt = h2c::packet(h2c::pkt::IQK, 1, &[1, 2, 3, 4]).unwrap();
    g.bench_function("H2C packet submit + kick + reclaim", |b| {
        b.iter(|| {
            h2cq.submit_inline(&TxDesc::h2c(32), black_box(&pkt))
                .unwrap();
            h2cq.kick(&hal);
            regs.set_word(
                TxQueue::H2c.idx().unwrap(),
                u32::from(h2cq.index().wp()) << 16,
            );
            black_box(h2cq.reclaim().unwrap());
        });
    });

    let mut rx: RxRing<Buf, &Regs> = RxRing::new(
        &regs,
        dma(64 * 8, 0x50_0000),
        dma(64 * 2048, 0x60_0000),
        64,
        2048,
    )
    .unwrap();
    let rd = RxDesc {
        pkt_len: 1000,
        ..RxDesc::default()
    }
    .encode();
    g.bench_function("RX poll + next + release + publish", |b| {
        b.iter(|| {
            let slot = rx.index().wp();
            regs.set_word(
                rtw88::regs::RXBD_IDX_MPDUQ.offset,
                u32::from(rx.index().rx_slot(1, false)) << 16,
            );
            let _ = slot;
            rx.poll(&hal, 64).unwrap();
            if let RxNext::Buf(buf) = rx.next_buf() {
                rx.release(&buf);
            }
            black_box(rx.publish(&hal));
        });
    });

    let irq = IrqHandle::new(&regs, Masks::LINUX, true);
    g.bench_function("take_irq", |b| b.iter(|| black_box(irq.take_irq())));

    let mut r = BdIndex::new(256).unwrap();
    g.bench_function("ring math", |b| {
        b.iter(|| {
            let _ = r.tx_advance(black_box(3));
            black_box(probe_tx_avail(&r));
            let wp = r.wp();
            black_box(probe_tx_recalc(&mut r, u32::from(wp) << 16));
        });
    });

    g.bench_function("TX descriptor encode", |b| {
        let mut out = [0u8; 48];
        b.iter(|| black_box(&desc).encode_into(&mut out));
    });
    g.bench_function("RX descriptor decode + check", |b| {
        b.iter(|| black_box(RxDesc::decode(black_box(&rd)).unwrap().check(RX_BUF_SIZE)));
    });

    let mut phy = vec![0xffu8; 512];
    for (i, b) in phy.iter_mut().take(200).enumerate() {
        *b = if i % 9 == 0 {
            0x30 + (i / 9 % 8) as u8
        } else {
            i as u8
        };
    }
    g.bench_function("e-fuse logical replay", |b| {
        let mut log = vec![0xffu8; 512];
        b.iter(|| black_box(logical_map(black_box(&phy), 416, &mut log)));
    });

    let mut fw = vec![0u8; 64 + 2 * 4104];
    fw[0x24..0x28].copy_from_slice(&4096u32.to_le_bytes());
    fw[0x30..0x34].copy_from_slice(&4096u32.to_le_bytes());
    g.bench_function("firmware header parse", |b| {
        b.iter(|| black_box(FwImage::parse(black_box(&fw), Wcpu::W3081)));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
