//! Data-path cost against `NopHal` + `ArrayMmio` + `HostDma`: a frame
//! queued and kicked on a TX data channel, a page released by a report, an
//! H2C queued on the FWCMD ring, an RX buffer looked at and released, the
//! interrupt read, and the pure codecs (ring arithmetic, release report,
//! RX descriptor, firmware header).

#![allow(missing_docs, clippy::many_single_char_names)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Segment};
use realtek::ring::BdIndex;
use rtw89::chip::{RTL8852B, RxCh, TxCh};
use rtw89::irq::IrqHandle;
use rtw89::wire::bd::{Rpp, RppFormat, TxStatus};
use rtw89::wire::fw::{FwBin, PartSize, build_v0};
use rtw89::wire::h2c::H2cHdr;
use rtw89::wire::rxdesc::{RxDesc, RxdFormat};
use rtw89::wire::txwd::TxDesc;
use rtw89::{FwCmdRing, RxNext, RxRing, TxRing};

type Regs = ArrayMmio<{ 0x1400 / 4 }>;
type Buf = HostDma<Vec<u8>>;

/// What a reader inspects with `cargo asm`: the ring's room check (one
/// compare, one subtraction).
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
    let chip = &RTL8852B;
    let p = chip.pci;
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    let mut tx: TxRing<Buf, &Regs, 512> = TxRing::new(
        &regs,
        TxCh::Ach0,
        &p.dma.tx[0],
        &p.rings,
        dma(256 * 8, 0x10_0000),
        dma(512 * 128, 0x20_0000),
        256,
    )
    .unwrap();
    let body = TxDesc {
        wd_page: true,
        pkt_size: 1500,
        ..TxDesc::default()
    }
    .encode_v0();
    let frame = Segment::new(BusAddr(0x4000_0000), 1500);
    let idx = p.dma.tx[0].idx as usize;
    g.bench_function("tx transmit+kick+reclaim+release", |b| {
        b.iter(|| {
            let h = tx.transmit(black_box(&body), black_box(frame)).unwrap();
            tx.kick(&hal);
            // The device consumed it and reported it.
            regs.set_word(idx, u32::from(tx.index().wp()) << 16);
            let r = Rpp {
                seq: h.page,
                qsel: 0,
                status: TxStatus::Done,
                txch: 0,
                mac_id: 0,
            };
            black_box(tx.on_release(&r).unwrap());
        });
    });

    let mut fw: FwCmdRing<Buf, &Regs> = FwCmdRing::new(
        &regs,
        &p.dma.tx[12],
        chip.fwcmd,
        dma(64 * 8, 0x30_0000),
        dma(64 * 2048, 0x40_0000),
        64,
    )
    .unwrap();
    let fidx = p.dma.tx[12].idx as usize;
    let hdr = H2cHdr {
        cat: 1,
        class: 8,
        func: 1,
        done_ack: true,
        ..H2cHdr::default()
    };
    g.bench_function("h2c submit+kick+reclaim", |b| {
        b.iter(|| {
            fw.submit_h2c(black_box(hdr), black_box(&[1, 2, 3, 4, 5, 6, 7, 8]))
                .unwrap();
            fw.kick(&hal);
            regs.set_word(fidx, u32::from(fw.state().wp) << 16);
            black_box(fw.reclaim().unwrap());
        });
    });

    let rx: RxRing<Buf, &Regs> = RxRing::new(
        &regs,
        RxCh::Rxq,
        &p.dma.rx[0],
        &p.rings,
        chip.rxd,
        false,
        dma(32 * 8, 0x80_0000),
        dma(32 * 2048, 0x90_0000),
        32,
        2048,
        1000,
    )
    .unwrap();
    // Every buffer holds a 1500-byte frame.
    let desc = RxDesc {
        pkt_size: 1500,
        ..RxDesc::default()
    }
    .encode(RxdFormat::Ax);
    let info = rtw89::wire::bd::RxBdInfo {
        fs: true,
        ls: true,
        len: 4 + 16 + 1500,
        tag: 0,
    };
    let mut img = vec![0u8; 32 * 2048];
    for i in 0..32 {
        img[i * 2048..i * 2048 + 4].copy_from_slice(&info.encode().to_le_bytes());
        img[i * 2048 + 4..i * 2048 + 20].copy_from_slice(&desc[..16]);
    }
    let (bd, _) = rx.into_buffers();
    let mut rx: RxRing<Buf, &Regs> = RxRing::new(
        &regs,
        RxCh::Rxq,
        &p.dma.rx[0],
        &p.rings,
        chip.rxd,
        false,
        bd,
        HostDma::new(img, BusAddr(0x90_0000)),
        32,
        2048,
        1000,
    )
    .unwrap();
    let ridx = p.dma.rx[0].idx as usize;
    g.bench_function("rx poll+next+release+publish", |b| {
        b.iter(|| {
            let next = (rx.index().wp() + 1) % 32;
            regs.set_word(ridx, u32::from(next) << 16);
            rx.poll(&hal).unwrap();
            if let RxNext::Buf(buf) = rx.next_buf().unwrap() {
                black_box(buf.len);
                rx.release(&buf);
            }
            rx.publish(&hal);
        });
    });

    let irq = IrqHandle::new(&regs, p.intr, p.masks);
    g.bench_function("take_irq", |b| b.iter(|| black_box(irq.take_irq())));

    let mut ring = BdIndex::new(256).unwrap();
    g.bench_function("ring tx_avail", |b| {
        b.iter(|| black_box(probe_tx_avail(black_box(&ring))));
    });
    g.bench_function("ring tx_recalc", |b| {
        b.iter(|| {
            let _ = ring.tx_advance(1);
            let reg = u32::from(ring.wp()) << 16;
            black_box(probe_tx_recalc(&mut ring, reg))
        });
    });

    let rpp = Rpp {
        seq: 7,
        qsel: 2,
        status: TxStatus::Done,
        txch: 2,
        mac_id: 3,
    }
    .encode(RppFormat::V0);
    g.bench_function("rpp decode", |b| {
        b.iter(|| black_box(Rpp::decode(RppFormat::V0, black_box(&rpp))));
    });
    g.bench_function("rxdesc decode", |b| {
        b.iter(|| {
            black_box(RxDesc::decode(
                RxdFormat::Ax,
                black_box(&desc[..]),
                0,
                false,
            ))
        });
    });

    let secs: Vec<(u8, u32, Vec<u8>, bool)> = (0..6)
        .map(|i| (5, i << 12, vec![i as u8; 4000], false))
        .collect();
    let refs: Vec<(u8, u32, &[u8], bool)> = secs
        .iter()
        .map(|(t, a, b, c)| (*t, *a, &b[..], *c))
        .collect();
    let mut suit = vec![0u8; 32 + 6 * 16 + 6 * 4000];
    let n = build_v0((0, 1, 2, 3), &refs, &mut suit);
    suit.truncate(n);
    g.bench_function("firmware header parse", |b| {
        b.iter(|| black_box(FwBin::parse(black_box(&suit), PartSize::Fixed)));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
