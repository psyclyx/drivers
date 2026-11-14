//! Data-path cost against a `Hal` whose MMIO is a plain array and whose DMA
//! is host memory: what the abstractions cost once monomorphised.
//!
//! Measured:
//!
//! * `bulk_queue_doorbell`: `TransferRing::queue_bulk` for a one-TRB TD,
//!   the DMA fence, and the doorbell store.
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

use core::cell::{Cell, RefCell};
use core::future::{Future, ready};
use core::time::Duration;
use std::rc::Rc;

use criterion::{Criterion, Throughput, black_box, criterion_group, criterion_main};
use pure_hw::{BusAddr, DmaBuffer, Fence, Hal, Instant, Mmio};
use pure_xhci::quirks::Quirks;
use pure_xhci::ring::EventRing;
use pure_xhci::wire::{CompletionCode, Normal, NormalFlags, TransferEvent, Trb, TrbType};
use pure_xhci::xfer::{BulkRequest, Completion, Doorbells, Interrupter, TransferRing};

/// Registers as a flat array of `Cell<u32>`: every access is one load or
/// store (and the index check the array needs).
struct ArrayMmio {
    regs: Box<[Cell<u32>]>,
}

impl ArrayMmio {
    fn new(len: usize) -> Self {
        Self {
            regs: (0..len / 4).map(|_| Cell::new(0)).collect(),
        }
    }
}

impl Mmio for ArrayMmio {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        self.regs[offset / 4].get()
    }
    #[inline(always)]
    fn write32(&self, offset: usize, value: u32) {
        self.regs[offset / 4].set(value);
    }
    #[inline(always)]
    fn read16(&self, offset: usize) -> u16 {
        (self.read32(offset & !3) >> ((offset & 2) * 8)) as u16
    }
    #[inline(always)]
    fn write16(&self, offset: usize, value: u16) {
        let shift = (offset & 2) * 8;
        let cur = self.read32(offset & !3) & !(0xffff << shift);
        self.write32(offset & !3, cur | (u32::from(value) << shift));
    }
    #[inline(always)]
    fn read8(&self, offset: usize) -> u8 {
        (self.read32(offset & !3) >> ((offset & 3) * 8)) as u8
    }
    #[inline(always)]
    fn write8(&self, offset: usize, value: u8) {
        let shift = (offset & 3) * 8;
        let cur = self.read32(offset & !3) & !(0xff << shift);
        self.write32(offset & !3, cur | (u32::from(value) << shift));
    }
}

/// Host memory the benchmark can also write into from outside (to play the
/// controller writing an event).
#[derive(Clone)]
struct SharedDma {
    bytes: Rc<RefCell<Vec<u8>>>,
    bus: BusAddr,
}

impl SharedDma {
    fn new(len: usize, bus: u64) -> Self {
        Self {
            bytes: Rc::new(RefCell::new(vec![0; len])),
            bus: BusAddr(bus),
        }
    }
}

impl DmaBuffer for SharedDma {
    #[inline(always)]
    fn bus_addr(&self) -> BusAddr {
        self.bus
    }
    #[inline(always)]
    fn len(&self) -> usize {
        self.bytes.borrow().len()
    }
    #[inline(always)]
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        dst.copy_from_slice(&self.bytes.borrow()[offset..offset + dst.len()]);
    }
    #[inline(always)]
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.bytes.borrow_mut()[offset..offset + src.len()].copy_from_slice(src);
    }
}

struct NopHal;

impl Hal for NopHal {
    type Mmio = ArrayMmio;
    type Dma = SharedDma;
    #[inline(always)]
    fn now(&self) -> Instant {
        Instant::ZERO
    }
    fn sleep(&self, _d: Duration) -> impl Future<Output = ()> + '_ {
        ready(())
    }
    #[inline(always)]
    fn fence(&self, _f: Fence) {}
}

/// The doorbell write in isolation, for `cargo asm`.
#[inline(never)]
fn doorbell_probe(db: &Doorbells<&ArrayMmio>, slot: u8, dci: u8) {
    db.ring(slot, dci, 0);
}

struct Bench {
    hal: NopHal,
    mmio: ArrayMmio,
    ring: TransferRing<SharedDma>,
    intr: Interrupter<&'static ArrayMmio, SharedDma>,
    event_mem: SharedDma,
    /// Controller-side event ring enqueue (slot index, cycle).
    ev_enq: u32,
    ev_cycle: bool,
    /// Controller-side transfer ring dequeue (slot index).
    hw_deq: u32,
    token: u32,
}

const EVENT_TRBS: u32 = 256;

fn bench_setup() -> Bench {
    let mmio: &'static ArrayMmio = Box::leak(Box::new(ArrayMmio::new(0x3000)));
    let ring = TransferRing::new(
        SharedDma::new(256 * 16, 0x1_0000),
        256,
        Quirks::SPURIOUS_SUCCESS,
        0x110,
    )
    .unwrap();
    let event_mem = SharedDma::new(EVENT_TRBS as usize * 16, 0x2_0000);
    let event_ring = EventRing::new(event_mem.clone(), EVENT_TRBS).unwrap();
    let erst = SharedDma::new(64, 0x3_0000);
    let intr = Interrupter::new(
        pure_hw::Window::new(mmio, 0x1020),
        event_ring,
        erst,
        Quirks::NONE,
    )
    .unwrap();
    Bench {
        hal: NopHal,
        mmio: ArrayMmio::new(0x3000),
        ring,
        intr,
        event_mem,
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
        self.ring.queue_bulk(&req).unwrap();
        self.hal.fence(Fence::DmaWrite);
        let db = Doorbells::new(&self.mmio, 0x2000);
        doorbell_probe(&db, 1, 3);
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
        self.event_mem.write_bytes(self.ev_enq as usize * 16, &trb);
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
