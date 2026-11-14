//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per transfer.
//!
//! Measured:
//!
//! * `bulk_queue_doorbell`: `TransferRing::queue_bulk` for a one-TRB TD
//!   (plan, encode, write 16 bytes, hand over the cycle bit) and the
//!   doorbell store.
//! * `event_poll_complete`: `Interrupter::poll` on a ring holding one
//!   Transfer Event (cycle-bit load, fence, 16-byte read, decode) followed
//!   by `TransferRing::complete` (TD lookup, length arithmetic, retire).
//! * `bulk_round_trip`: both halves back to back, as a kernel's submit +
//!   interrupt path would run them.
//! * `trb_encode`, `trb_decode`: the wire codec alone.
//!
//! `doorbell_probe` is `#[inline(never)]` so `cargo asm --bench datapath
//! doorbell_probe` shows the doorbell write as the single store (plus the
//! array-bounds check the array-backed `Mmio` itself adds).

#![allow(
    missing_docs,
    clippy::many_single_char_names,
    clippy::items_after_statements
)]

use core::time::Duration;

use criterion::{Criterion, Throughput, black_box, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal, Window};
use pure_xhci::quirks::Quirks;
use pure_xhci::ring::EventRing;
use pure_xhci::wire::{CompletionCode, Normal, NormalFlags, TransferEvent, Trb, TrbType};
use pure_xhci::xfer::{BulkRequest, Completion, Doorbells, Interrupter, TransferRing};

/// 0x3000 bytes of registers: operational at 0x20, runtime at 0x1000,
/// doorbells at 0x2000, as the device model lays them out.
type Mmio = ArrayMmio<0xc00>;
type Dma = HostDma<Vec<u8>>;
type Hal = NopHal<Mmio, Dma>;

/// The doorbell write in isolation, for `cargo asm`.
#[inline(never)]
fn doorbell_probe(hal: Hal, db: &Doorbells<&Mmio>, slot: u8, dci: u8) {
    db.ring(&hal, slot, dci, 0);
}

struct Bench {
    hal: Hal,
    mmio: &'static Mmio,
    ring: TransferRing<Dma>,
    intr: Interrupter<&'static Mmio, Dma>,
    /// Controller-side event ring enqueue (slot index, cycle).
    ev_enq: u32,
    ev_cycle: bool,
    /// Controller-side transfer ring dequeue (slot index).
    hw_deq: u32,
    token: u32,
}

const EVENT_TRBS: u32 = 256;

fn bench_setup() -> Bench {
    let mmio: &'static Mmio = Box::leak(Box::new(ArrayMmio::new()));
    let ring = TransferRing::new(
        HostDma::new(vec![0u8; 256 * 16], BusAddr(0x1_0000)),
        256,
        Quirks::SPURIOUS_SUCCESS,
        0x110,
    )
    .unwrap();
    let event_ring = EventRing::new(
        HostDma::new(vec![0u8; EVENT_TRBS as usize * 16], BusAddr(0x2_0000)),
        EVENT_TRBS,
    )
    .unwrap();
    let erst = HostDma::new(vec![0u8; 64], BusAddr(0x3_0000));
    let intr = Interrupter::new(Window::new(mmio, 0x1020), event_ring, erst, Quirks::NONE).unwrap();
    Bench {
        hal: NopHal::new(),
        mmio,
        ring,
        intr,
        ev_enq: 0,
        ev_cycle: true,
        hw_deq: 0,
        token: 0,
    }
}

impl Bench {
    #[inline(always)]
    fn queue(&mut self) -> u32 {
        self.token += 1;
        let req = BulkRequest {
            buffer: BusAddr(0x10_0000),
            len: 4096,
            dir_in: true,
            max_packet: 1024,
            token: self.token,
            event_data: None,
            interrupter: 0,
        };
        self.ring.queue_bulk(&self.hal, &req).unwrap();
        let db = Doorbells::new(self.mmio, 0x2000);
        doorbell_probe(self.hal, &db, 1, 3);
        self.token
    }

    /// Play the controller: consume the oldest queued one-TRB TD and write
    /// its Transfer Event.
    #[inline(always)]
    fn controller_completes(&mut self) {
        let idx = self.ring.ring().index();
        let trb_idx = self.hw_deq;
        self.hw_deq = idx.next(trb_idx);
        let ev = TransferEvent {
            trb_pointer: self.ring.ring().addr_of(trb_idx).0,
            residual: 0,
            code: CompletionCode::Success,
            event_data: false,
            ep_id: 3,
            slot_id: 1,
        };
        let trb = ev.encode(self.ev_cycle).to_bytes();
        self.intr
            .ring_mut()
            .buffer_mut()
            .write_bytes(self.ev_enq as usize * 16, &trb);
        self.ev_enq += 1;
        if self.ev_enq == EVENT_TRBS {
            self.ev_enq = 0;
            self.ev_cycle = !self.ev_cycle;
        }
    }

    #[inline(always)]
    fn poll_complete(&mut self) -> Completion {
        let ev = self.intr.poll(&self.hal).expect("event present");
        let pure_xhci::wire::Event::Transfer(te) = ev else {
            unreachable!()
        };
        self.ring.complete(&te)
    }
}

fn datapath(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    // Batches stay under the TD FIFO depth (32) so nothing reports RingFull.
    const BATCH: u64 = 16;

    g.bench_function("bulk_queue_doorbell", |b| {
        let mut s = bench_setup();
        // Time a batch of submissions; drain them out of band, untimed.
        b.iter_custom(|iters| {
            let mut total = Duration::ZERO;
            let mut done = 0;
            while done < iters {
                let n = BATCH.min(iters - done);
                let t = std::time::Instant::now();
                for _ in 0..n {
                    black_box(s.queue());
                }
                total += t.elapsed();
                for _ in 0..n {
                    s.controller_completes();
                    black_box(s.poll_complete());
                }
                done += n;
            }
            total
        });
    });

    g.bench_function("event_poll_complete", |b| {
        let mut s = bench_setup();
        // Queue and "complete" a batch out of band, then time only the
        // handler side over the batch.
        b.iter_custom(|iters| {
            let mut total = Duration::ZERO;
            let mut done = 0;
            while done < iters {
                let n = BATCH.min(iters - done);
                for _ in 0..n {
                    s.queue();
                    s.controller_completes();
                }
                let t = std::time::Instant::now();
                for _ in 0..n {
                    black_box(s.poll_complete());
                }
                total += t.elapsed();
                done += n;
            }
            total
        });
    });

    g.bench_function("bulk_round_trip", |b| {
        let mut s = bench_setup();
        b.iter(|| {
            s.queue();
            s.controller_completes();
            black_box(s.poll_complete())
        });
    });

    g.bench_function("trb_encode", |b| {
        let n = Normal {
            buffer: 0x1234_5678_9abc_def0,
            length: 4096,
            td_size: 3,
            interrupter: 0,
            flags: NormalFlags {
                isp: true,
                ioc: true,
                ..Default::default()
            },
        };
        b.iter(|| black_box(black_box(n).encode(true)));
    });

    g.bench_function("trb_decode", |b| {
        let t = Trb::new(
            0x9abc_def0,
            0x1234_5678,
            4096 | (3 << 17),
            (TrbType::TransferEvent as u32) << 10 | 1 | (3 << 16) | (1 << 24),
        );
        b.iter(|| black_box(pure_xhci::wire::Event::decode(black_box(&t), false)));
    });

    g.finish();
}

criterion_group!(benches, datapath);
criterion_main!(benches);
