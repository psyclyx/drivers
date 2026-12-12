//! Data-path cost against a device that is not there: BAR0 is an array,
//! DMA is a `Vec<u8>`, fences are no-ops. What remains is the driver's
//! own work per frame: three 16-byte segments written, the CQ-update
//! flag, a doorbell record and one 64-bit BlueFlame store to send; one
//! ownership-byte load and a 64-byte CQE read to complete; a 16-byte
//! data segment and a record store to re-post a receive buffer.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Segment};
use mlx5::rx::{Rx, RxIds, RxQueue, RxState};
use mlx5::tx::{TxFlags, TxHandle, TxIds, TxQueue, TxState};
use mlx5::wire::cqe::{Cqe, checks, opcode};

/// UAR page 1's doorbells end at 0x1808.
type BenchMmio = ArrayMmio<0x800>;
type BenchDma = HostDma<Vec<u8>>;
type BenchHal = NopHal;

const LOG: u8 = 10;
const RING: u32 = 1 << LOG;

fn tx_queue() -> TxQueue<BenchMmio, BenchDma> {
    let sq = HostDma::new(
        vec![0u8; TxQueue::<BenchMmio, BenchDma>::sq_bytes(LOG)],
        BusAddr(0x10_0000),
    );
    let cq = HostDma::new(
        vec![0u8; TxQueue::<BenchMmio, BenchDma>::cq_bytes(LOG)],
        BusAddr(0x20_0000),
    );
    // new() lays the rings out as the device expects them; from_parts()
    // then names the objects as CREATE_SQ and CREATE_CQ would have.
    let (sq, cq) = TxQueue::new(sq, cq, ArrayMmio::<0x800>::new(), LOG)
        .unwrap()
        .into_buffers();
    let ids = TxIds {
        sqn: 0x11,
        cqn: 0x12,
        lkey: 0x100,
        uar: 1,
    };
    let st = TxState {
        pc: 0,
        cc: 0,
        rung: 0,
        cq_cc: 0,
        arm_sn: 0,
    };
    TxQueue::from_parts(sq, cq, ArrayMmio::new(), LOG, ids, st).unwrap()
}

fn rx_queue() -> RxQueue<BenchMmio, BenchDma> {
    let rq = HostDma::new(
        vec![0u8; RxQueue::<BenchMmio, BenchDma>::rq_bytes(LOG)],
        BusAddr(0x30_0000),
    );
    let cq = HostDma::new(
        vec![0u8; RxQueue::<BenchMmio, BenchDma>::cq_bytes(LOG)],
        BusAddr(0x40_0000),
    );
    let (rq, cq) = RxQueue::new(rq, cq, ArrayMmio::<0x800>::new(), LOG)
        .unwrap()
        .into_buffers();
    let ids = RxIds {
        rqn: 0x21,
        cqn: 0x22,
        lkey: 0x100,
        uar: 1,
    };
    let st = RxState {
        pc: 0,
        cc: 0,
        cq_cc: 0,
        arm_sn: 0,
    };
    RxQueue::from_parts(rq, cq, ArrayMmio::new(), LOG, ids, st).unwrap()
}

/// What a reader inspects with `cargo asm`: one frame, one doorbell.
#[inline(never)]
pub fn probe_transmit(
    tx: &mut TxQueue<BenchMmio, BenchDma>,
    hal: &BenchHal,
    seg: Segment,
) -> Option<TxHandle> {
    tx.transmit(hal, &[seg], TxFlags { csum: true }).ok()
}

/// What a reader inspects with `cargo asm`: the receive completion poll.
#[inline(never)]
pub fn probe_receive(rx: &mut RxQueue<BenchMmio, BenchDma>, hal: &BenchHal) -> Option<Rx> {
    rx.receive(hal).and_then(Result::ok)
}

fn complete(cq: &mut mlx5::cq::Cq<BenchDma>, cc: u32, e: Cqe) {
    let slot = (cc & (RING - 1)) as usize;
    let owner = ((cc >> LOG) & 1) as u8;
    cq.buffer_mut().bytes_mut()[slot * 64..slot * 64 + 64].copy_from_slice(&e.encode(owner));
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let mut g = c.benchmark_group("mlx5");
    g.throughput(Throughput::Elements(1));

    let mut tx = tx_queue();
    let seg = Segment::new(BusAddr(0x50_0000), 64);
    g.bench_function("transmit + reap", |b| {
        b.iter(|| {
            let h = probe_transmit(&mut tx, &hal, black_box(seg)).unwrap();
            let cc = tx.cq_mut().consumer_counter();
            complete(
                tx.cq_mut(),
                cc,
                Cqe {
                    opcode: opcode::REQ,
                    wqe_counter: h.counter,
                    ..Cqe::default()
                },
            );
            black_box(tx.reap(&hal));
        });
    });

    let mut rx = rx_queue();
    for i in 0..RING {
        rx.post(Segment::new(BusAddr(0x60_0000 + u64::from(i) * 2048), 2048));
    }
    rx.ring(&hal);
    g.bench_function("receive + re-post", |b| {
        b.iter(|| {
            let st = rx.state();
            complete(
                rx.cq_mut(),
                st.cq_cc,
                Cqe {
                    opcode: opcode::RESP_SEND,
                    wqe_counter: st.cc,
                    byte_cnt: 60,
                    checks: checks::L3_OK | checks::L4_OK,
                    ..Cqe::default()
                },
            );
            let r = probe_receive(&mut rx, &hal).unwrap();
            rx.post(Segment::new(
                BusAddr(0x60_0000 + u64::from(r.slot) * 2048),
                2048,
            ));
            rx.ring(&hal);
            black_box(r);
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
