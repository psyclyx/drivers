//! Data-path cost of the NCM driver against `pure_hw::NopHal` with
//! `HostDma` memory: the crate's own work per datagram, without a host
//! controller underneath (`pure-xhci`'s bench measures the transfer
//! queueing).
//!
//! Measured (per datagram unless noted):
//!
//! * `tx_push_64`, `tx_push_1514`: copy a frame into the NTB with
//!   Linux's alignment and NDP bookkeeping, finishing the NTB (NDP write,
//!   padding, NTH, `sync_for_device`) whenever it is full; the finish is
//!   amortised over the datagrams it closes (40 small or 10 full-size per
//!   16 KiB NTB).
//! * `tx_finish_small`: closing an NTB of one 64-byte frame (NDP, NTH,
//!   short-packet rule).
//! * `rx_parse_64`, `rx_parse_1514`: `RxParser::receive` (sync, fence,
//!   NTH checks) and iterating the datagram offsets of an NTB the
//!   aggregator built: 40 small or 10 full-size frames.
//! * `status`: a NETWORK_CONNECTION notification through `LinkState`.

#![allow(missing_docs)]

use criterion::{Criterion, Throughput, black_box, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, NopHal};
use pure_usb_ncm::wire::cdc::Notification;
use pure_usb_ncm::{Limits, LinkState, NtbFormat, Push, RxParser, TxAggregator, TxParams};

type Dma = HostDma<Vec<u8>>;
type Hal = NopHal<ArrayMmio<4>, Dma>;

/// What `Ncm::bind` negotiates with a typical high-speed device
/// (dwNtbOutMaxSize 32 KiB, divisor 4, remainder 0, alignment 4).
fn params() -> TxParams {
    TxParams {
        format: NtbFormat::Ntb16,
        tx_max: 16385,
        max_datagrams: 40,
        modulus: 4,
        remainder: 2,
        ndp_modulus: 4,
        max_ndp_size: 8 + 41 * 4,
        min_tx_pkt: 16385 - 3 * 512,
        maxpacket: 512,
        ndp_to_end: false,
        send_zlp: false,
    }
}

fn filled(len: usize, n: usize) -> (Dma, u32) {
    let mut tx = TxAggregator::new(params(), &Limits::LINUX).unwrap();
    let mut buf = HostDma::new(vec![0u8; 16385], BusAddr(0x10_0000));
    let frame = vec![0x5au8; len];
    for _ in 0..n {
        assert!(matches!(tx.push(&mut buf, &frame), Push::Queued { .. }));
    }
    let ntb = tx.finish(&mut buf).unwrap();
    (buf, ntb.segment.len)
}

fn bench(c: &mut Criterion) {
    let hal = Hal::new();
    let lim = Limits::LINUX;
    let mut g = c.benchmark_group("ncm");
    g.throughput(Throughput::Elements(1));

    for len in [64usize, 1514] {
        let mut tx = TxAggregator::new(params(), &lim).unwrap();
        let mut buf = HostDma::new(vec![0u8; 16385], BusAddr(0x10_0000));
        let frame = vec![0x5au8; len];
        g.bench_function(format!("tx_push_{len}"), |b| {
            b.iter(|| match tx.push(&mut buf, black_box(&frame)) {
                Push::Queued { ready: false } => {}
                Push::Queued { ready: true } => {
                    black_box(tx.finish(&mut buf));
                }
                Push::Full => {
                    black_box(tx.finish(&mut buf));
                    let _ = tx.push(&mut buf, &frame);
                }
                p => panic!("{p:?}"),
            });
        });
    }

    {
        let mut tx = TxAggregator::new(params(), &lim).unwrap();
        let mut buf = HostDma::new(vec![0u8; 16385], BusAddr(0x10_0000));
        let frame = [0x5au8; 64];
        g.bench_function("tx_finish_small", |b| {
            b.iter(|| {
                let _ = tx.push(&mut buf, black_box(&frame));
                black_box(tx.finish(&mut buf))
            });
        });
    }

    for (len, n) in [(64usize, 40usize), (1514, 10)] {
        let (buf, total) = filled(len, n);
        let mut rx = RxParser::new(NtbFormat::Ntb16, 16384 + 1, 50);
        g.throughput(Throughput::Elements(n as u64));
        g.bench_function(format!("rx_parse_{len}"), |b| {
            b.iter(|| {
                let mut sum = 0u32;
                for d in rx.receive(&hal, black_box(&buf), total).unwrap() {
                    sum = sum.wrapping_add(d.offset ^ d.len);
                }
                black_box(sum)
            });
        });
    }

    g.throughput(Throughput::Elements(1));
    let mut link = LinkState::new();
    let on = Notification {
        request_type: 0xa1,
        kind: 0,
        value: 1,
        index: 0,
        length: 0,
    }
    .to_bytes();
    let mut off = on;
    off[2] = 0;
    let notes = [
        HostDma::new(on.to_vec(), BusAddr(0x20_0000)),
        HostDma::new(off.to_vec(), BusAddr(0x20_1000)),
    ];
    let mut i = 0usize;
    g.bench_function("status", |b| {
        b.iter(|| {
            i ^= 1;
            black_box(link.receive(&hal, &notes[i], 8))
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
