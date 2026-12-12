//! Data-path cost against a device that is not there: BAR1 is an array,
//! DMA is a `Vec<u8>`, fences are no-ops. What remains is the driver's
//! own work per frame: a 16-byte BD and one 64-bit doorbell store to
//! send; a valid-bit load and a 16-byte completion read to reap it; two
//! entries read to receive a frame and a 16-byte BD plus a doorbell to
//! re-post its buffer.

#![allow(missing_docs, clippy::many_single_char_names)]

use bnxt::wire::bd::tx_opaque;
use bnxt::wire::cmpl::{RxCmpl, TxCmpl, cmp_type, v_for};
use bnxt::wire::db::{DbFormat, DbRing, Doorbell};
use bnxt::{Rx, RxIds, RxQueue, RxState, TxFlags, TxHandle, TxIds, TxQueue, TxState};
use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Segment};

/// The P5 doorbell at 0x100 (eight bytes).
type BenchMmio = ArrayMmio<0x80>;
fn bar1() -> BenchMmio {
    ArrayMmio::new()
}
type BenchDma = HostDma<Vec<u8>>;
type BenchHal = NopHal;

const LOG: u8 = 8;
const RING: u32 = 1 << LOG;
const DB: usize = 0x100;

fn buf(bytes: usize, at: u64) -> BenchDma {
    HostDma::new(vec![0u8; bytes], BusAddr(at))
}

fn tx_queue() -> TxQueue<BenchMmio, BenchDma> {
    // new() lays the rings out as the device expects them; from_parts()
    // then names them as RING_ALLOC would have.
    let (ring, cq) = TxQueue::new(
        buf(TxQueue::<BenchMmio, BenchDma>::ring_bytes(LOG), 0x10_0000),
        buf(TxQueue::<BenchMmio, BenchDma>::cq_bytes(LOG), 0x20_0000),
        bar1(),
        LOG,
        LOG,
    )
    .unwrap()
    .into_buffers();
    let ids = TxIds {
        ring: 0x11,
        cq: 0x12,
        tx_db: Doorbell::new(DbFormat::P5, DbRing::Tx, 1, 0x11, LOG, DB),
        cq_db: Doorbell::new(DbFormat::P5, DbRing::Cq, 1, 0x12, LOG, DB),
    };
    TxQueue::from_parts(ring, cq, bar1(), LOG, LOG, ids, TxState::default()).unwrap()
}

fn rx_queue() -> RxQueue<BenchMmio, BenchDma> {
    let (ring, cq, _) = RxQueue::new(
        buf(RxQueue::<BenchMmio, BenchDma>::ring_bytes(LOG), 0x30_0000),
        buf(RxQueue::<BenchMmio, BenchDma>::cq_bytes(LOG + 1), 0x40_0000),
        bar1(),
        LOG,
        LOG + 1,
        2048,
    )
    .unwrap()
    .into_buffers();
    let ids = RxIds {
        ring: 0x21,
        cq: 0x22,
        agg: None,
        group: None,
        rx_db: Doorbell::new(DbFormat::P5, DbRing::Rx, 2, 0x21, LOG, DB),
        cq_db: Doorbell::new(DbFormat::P5, DbRing::Cq, 2, 0x22, LOG + 1, DB),
        agg_db: None,
    };
    RxQueue::from_parts(
        ring,
        cq,
        None,
        bar1(),
        LOG,
        LOG + 1,
        2048,
        ids,
        RxState::default(),
    )
    .unwrap()
}

/// What a reader inspects with `cargo asm`: one frame, one doorbell.
#[inline(never)]
pub fn probe_transmit(
    tx: &mut TxQueue<BenchMmio, BenchDma>,
    hal: &BenchHal,
    seg: Segment,
) -> Option<TxHandle> {
    tx.transmit(hal, &[seg], TxFlags::default()).ok()
}

/// What a reader inspects with `cargo asm`: the receive completion poll.
#[inline(never)]
pub fn probe_receive(rx: &mut RxQueue<BenchMmio, BenchDma>, hal: &BenchHal) -> Option<Rx> {
    rx.receive(hal).and_then(Result::ok)
}

fn put(cq: &mut BenchDma, raw: u32, size: u32, e: &[u8; 16]) {
    let slot = (raw & (size - 1)) as usize;
    let mut e = *e;
    e[8] = (e[8] & !1) | u8::from(v_for(raw, size));
    cq.bytes_mut()[slot * 16..slot * 16 + 16].copy_from_slice(&e);
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let mut g = c.benchmark_group("bnxt");
    g.throughput(Throughput::Elements(1));

    let mut tx = tx_queue();
    let seg = Segment::new(BusAddr(0x50_0000), 64);
    g.bench_function("transmit + reap", |b| {
        b.iter(|| {
            let h = probe_transmit(&mut tx, &hal, black_box(seg)).unwrap();
            let raw = tx.state().cq_raw;
            let e = TxCmpl {
                kind: cmp_type::TX_L2,
                opaque: tx_opaque(h.slot, h.bds),
                error: false,
                errors: 0,
                sq_cons_idx: 0,
            }
            .encode(false);
            put(tx.cq_buffer_mut(), raw, RING, &e);
            black_box(tx.reap(&hal));
        });
    });

    let mut rx = rx_queue();
    for i in 0..RING - 1 {
        rx.post(Segment::new(BusAddr(0x60_0000 + u64::from(i) * 2048), 2048))
            .unwrap();
    }
    rx.ring(&hal);
    g.bench_function("receive + re-post", |b| {
        b.iter(|| {
            let st = rx.state();
            let (a, e) = RxCmpl {
                kind: cmp_type::RX_L2,
                len: 60,
                opaque: st.bds.head,
                ..RxCmpl::default()
            }
            .encode(false);
            put(rx.cq_buffer_mut(), st.cq_raw, 2 * RING, &a);
            put(rx.cq_buffer_mut(), st.cq_raw.wrapping_add(1), 2 * RING, &e);
            let r = probe_receive(&mut rx, &hal).unwrap();
            rx.post(Segment::new(
                BusAddr(0x60_0000 + u64::from(r.slot) * 2048),
                2048,
            ))
            .unwrap();
            rx.ring(&hal);
            black_box(r);
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
