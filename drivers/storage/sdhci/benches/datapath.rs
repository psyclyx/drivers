//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per request.
//!
//! * `rw_request` builds a block request (`mmc_blk_rw_rq_prep`): opcode,
//!   address unit, CMD23 decision, data timeout.
//! * `issue_poll/read_8` issues an 8-sector ADMA2 read (`sdhci_send_command`:
//!   inhibit check, timeout, ADMA table, DMA select, block size/count,
//!   argument, transfer mode, fence, `COMMAND`), then a fake controller
//!   posts Command Complete + Transfer Complete and `poll` (`sdhci_irq`)
//!   acknowledges, reads the response and finishes the request.
//! * `issue_poll/read_128_sg16` is the same for 64 KiB over 16 segments.
//! * `adma_build/64` writes a 64-entry ADMA2 table.
//!
//! `INT_STATUS` is write-1-to-clear on real hardware; the one piece of
//! device behaviour the bench adds over `ArrayMmio` is that rule
//! (`W1cStatus`), so `poll` sees an acknowledged status go to zero.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, Mmio, NopHal};
use sdhci::card::{Card, CardKind, io};
use sdhci::quirks::sdhci_key;
use sdhci::regs;
use sdhci::wire::Direction;
use sdhci::wire::adma::{self, AdmaLayout, AdmaRules};
use sdhci::{Config, Controller, PciId, Poll, Segment};

/// `ArrayMmio` with `INT_STATUS` (0x30) write-1-to-clear.
#[derive(Default)]
struct W1cStatus(ArrayMmio<64>);

impl Mmio for W1cStatus {
    #[inline(always)]
    fn read32(&self, o: usize) -> u32 {
        self.0.read32(o)
    }
    #[inline(always)]
    fn write32(&self, o: usize, v: u32) {
        if o == regs::INT_STATUS.offset {
            self.0.set_word(o, self.0.word(o) & !v);
        } else {
            self.0.write32(o, v);
        }
    }
    #[inline(always)]
    fn read16(&self, o: usize) -> u16 {
        self.0.read16(o)
    }
    #[inline(always)]
    fn write16(&self, o: usize, v: u16) {
        self.0.write16(o, v);
    }
    #[inline(always)]
    fn read8(&self, o: usize) -> u8 {
        self.0.read8(o)
    }
    #[inline(always)]
    fn write8(&self, o: usize, v: u8) {
        self.0.write8(o, v);
    }
}

type BenchHal = NopHal<W1cStatus, HostDma<Vec<u8>>>;
type Ctrl = Controller<W1cStatus, HostDma<Vec<u8>>>;

fn controller() -> Ctrl {
    let m = W1cStatus::default();
    // v3.00; SDMA, ADMA2, 64-bit, high speed, 3.3 V, 200 MHz, 52 MHz timeout clock.
    m.0.set_word(regs::SLOT_INT_STATUS.offset, 2 << 16);
    m.0.set_word(regs::CAPABILITIES.offset, 0x15e8_c8b4);
    // PRESENT_STATE: card present, stable, write enabled, lines high.
    m.0.set_word(regs::PRESENT_STATE.offset, 0x01ff_0000);
    let table = HostDma::new(vec![0u8; 4096], BusAddr(0x10_0000));
    let cfg = Config::for_pci(sdhci_key(PciId::new(0x1b36, 0x0007))).unwrap();
    Controller::new(m, Some(table), cfg).unwrap()
}

fn card() -> Card {
    // An eMMC device: CMD23 always, so the controller sends Auto CMD23 and
    // the request is one command and one transfer.
    let mut c = Card::blank(CardKind::Mmc, 0);
    c.sectors = 1 << 24;
    c.blockaddr = true;
    c
}

#[inline(always)]
fn round_trip(ctrl: &mut Ctrl, hal: &BenchHal, c: &Card, segs: &[Segment], n: u16) {
    let req = io::rw_request(ctrl, c, Direction::Read, 0, n, segs).unwrap();
    ctrl.issue(hal, &req).unwrap();
    // The fake controller: command and transfer complete.
    ctrl.mmio().0.set_word(regs::INT_STATUS.offset, 0b11);
    match ctrl.poll(hal).unwrap() {
        Poll::Done(d) => {
            black_box(d);
        }
        Poll::Pending | Poll::Idle => unreachable!(),
    }
}

fn bench(cr: &mut Criterion) {
    let hal = BenchHal::new();
    let c = card();
    let mut ctrl = controller();
    let one = [Segment::new(BusAddr(0x20_0000), 8 * 512)];

    cr.bench_function("rw_request", |b| {
        b.iter(|| {
            black_box(
                io::rw_request(
                    &ctrl,
                    black_box(&c),
                    Direction::Write,
                    black_box(77),
                    8,
                    &one,
                )
                .unwrap(),
            );
        });
    });

    let mut g = cr.benchmark_group("issue_poll");
    g.throughput(Throughput::Elements(1));
    g.bench_function("read_8", |b| {
        b.iter(|| round_trip(&mut ctrl, &hal, &c, &one, 8));
    });
    let sg: Vec<Segment> = (0..16)
        .map(|i| Segment::new(BusAddr(0x40_0000 + i * 0x2000), 4096))
        .collect();
    g.bench_function("read_128_sg16", |b| {
        b.iter(|| round_trip(&mut ctrl, &hal, &c, &sg, 128));
    });
    g.finish();

    let mut table = HostDma::new(vec![0u8; 64 * 12 + 12], BusAddr(0x50_0000));
    let segs: Vec<Segment> = (0..64)
        .map(|i| Segment::new(BusAddr(0x60_0000 + i * 0x1000), 4096))
        .collect();
    let mut g = cr.benchmark_group("adma_build");
    g.throughput(Throughput::Elements(64));
    g.bench_function("64", |b| {
        b.iter(|| {
            black_box(
                adma::build_table(
                    &mut table,
                    AdmaLayout::Addr64,
                    black_box(&segs),
                    AdmaRules::DEFAULT,
                )
                .unwrap(),
            );
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
