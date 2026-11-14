//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per I/O: build a 64-byte command, copy it into
//! the SQ, fence, one doorbell store; then one 16-bit load to see the
//! completion, a fence, a 16-byte copy, SQ head reclaim, one CQ doorbell
//! store.
//!
//! `submit_only` rings the doorbell per command with no completion.
//! `submit_complete` adds a fake device writing the CQE and the reap.

#![allow(missing_docs)]

use core::hint::black_box;
use core::time::Duration;

use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, Fence, Hal, Instant, Level};
use pure_nvme::io::{IoQueuePair, QueueGeometry};
use pure_nvme::prp::{PageSize, prps_for_small_transfer};
use pure_nvme::wire::nvm::ReadWrite;
use pure_nvme::wire::{Cqe, Status};

pub struct BenchHal;

impl Hal for BenchHal {
    // 0x1000 bytes of control registers + 8 KiB of doorbells.
    type Mmio = ArrayMmio<3072>;
    type Dma = HostDma<Vec<u8>>;
    #[inline(always)]
    fn now(&self) -> Instant {
        Instant::ZERO
    }
    fn sleep(&self, _: Duration) -> impl Future<Output = ()> + '_ {
        core::future::ready(())
    }
    #[inline(always)]
    fn fence(&self, _: Fence) {}
    #[inline(always)]
    fn log(&self, _: Level, _: core::fmt::Arguments<'_>) {}
    #[inline(always)]
    fn log_enabled(&self, _: Level) -> bool {
        false
    }
}

const DEPTH: u32 = 1024;

fn pair() -> IoQueuePair<BenchHal> {
    let geo = QueueGeometry {
        dstrd: 0,
        sqe_shift: 6,
        depth: DEPTH,
    };
    let sq = HostDma::new(vec![0u8; geo.sq_bytes()], BusAddr(0x10_0000));
    let cq = HostDma::new(vec![0u8; geo.cq_bytes()], BusAddr(0x20_0000));
    IoQueuePair::new(1, sq, cq, ArrayMmio::new(), &geo).unwrap()
}

/// The probe `scripts`/a reader inspects with `--emit asm`: one submit.
#[inline(never)]
pub fn probe_submit(
    pair: &mut IoQueuePair<BenchHal>,
    hal: &BenchHal,
    cmd: &pure_nvme::Sqe,
) -> bool {
    pair.submit(hal, cmd).is_ok()
}

/// A fake device: completes the oldest in-flight command.
struct FakeDevice {
    tail: u32,
    phase: bool,
    sq_head: u16,
}

impl FakeDevice {
    #[inline(always)]
    fn complete(&mut self, pair: &mut IoQueuePair<BenchHal>, cid: u16) {
        self.sq_head = (self.sq_head + 1) % DEPTH as u16;
        let cqe = Cqe::new(cid, 1, self.sq_head, Status::SUCCESS, self.phase, 0);
        pair.cq_mut().buffer_mut().bytes_mut()
            [self.tail as usize * 16..self.tail as usize * 16 + 16]
            .copy_from_slice(cqe.as_bytes());
        self.tail += 1;
        if self.tail == DEPTH {
            self.tail = 0;
            self.phase = !self.phase;
        }
    }
}

fn bench(c: &mut Criterion) {
    let hal = BenchHal;
    let prps = prps_for_small_transfer(PageSize::SHIFT_4K, BusAddr(0x30_0000), 4096).unwrap();
    let template = prps.apply(ReadWrite::new(1, 0, 8).read().unwrap());

    let mut g = c.benchmark_group("io");
    g.throughput(Throughput::Elements(1));

    g.bench_function("build_command", |b| {
        b.iter(|| {
            let mut cmd = prps.apply(ReadWrite::new(1, black_box(123), 8).read().unwrap());
            cmd.set_cid(black_box(7));
            black_box(cmd)
        });
    });

    g.bench_function("submit_only", |b| {
        let mut p = pair();
        let mut cid = 0u16;
        b.iter(|| {
            let mut cmd = template;
            cmd.set_cid(cid);
            cid = cid.wrapping_add(1);
            // Keep the ring from filling: pretend the device consumed everything.
            if p.free_slots() == 0 {
                p.reset();
            }
            black_box(probe_submit(&mut p, &hal, &cmd))
        });
    });

    g.bench_function("submit_complete", |b| {
        let mut p = pair();
        let mut dev = FakeDevice {
            tail: 0,
            phase: true,
            sq_head: 0,
        };
        let mut cid = 0u16;
        b.iter(|| {
            let mut cmd = template;
            cmd.set_cid(cid);
            p.submit(&hal, &cmd).unwrap();
            dev.complete(&mut p, cid);
            cid = cid.wrapping_add(1);
            let mut n = 0;
            for c in p.completions(&hal) {
                n += usize::from(c.status.is_success());
            }
            black_box(n)
        });
    });

    g.bench_function("poll_empty", |b| {
        let mut p = pair();
        b.iter(|| black_box(p.completions(&hal).next().is_none()));
    });

    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
