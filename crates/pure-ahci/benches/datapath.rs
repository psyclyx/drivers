//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per I/O: build an NCQ command, write the
//! 20-byte FIS, the PRDT entry and the 32-byte header into the command
//! table and list, fence, write `PxSACT` and `PxCI`; then one `PxSACT`
//! load to see the completion, a fence, an 8-byte SDB read, and the slot
//! release.
//!
//! `issue_only` issues NCQ reads, flushing the slot mask when all 32 are
//! taken. `issue_complete` adds a fake HBA clearing `PxSACT` and posting
//! the SDB FIS, then the completion scan. `completion_scan_32` drains a
//! batch of 32 completions from one SDB FIS.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_ahci::ctrl::Timeouts;
use pure_ahci::port::{Port, PortConfig, PortLayout, Segment, Slot};
use pure_ahci::quirks::{HardresetVariant, Quirks};
use pure_ahci::regs::{PORT_SCR_ACT, port_base};
use pure_ahci::wire::ata;
use pure_ahci::wire::fis::{H2dFis, SdbFis, rx_fis};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, NopHal};

/// The whole ABAR: 0x100 of host registers plus 32 port blocks.
type BenchHal = NopHal<ArrayMmio<1088>, HostDma<Vec<u8>>>;

fn port() -> Port<BenchHal> {
    let layout = PortLayout::new(32, 8).unwrap();
    let cfg = PortConfig {
        port: 0,
        s64a: true,
        sss: false,
        clo: true,
        ncq: true,
        alpm: false,
        partial: false,
        slumber: false,
        devslp: false,
        quirks: Quirks::NONE,
        no_debounce_delay: false,
        no_dipm: false,
        hardreset: HardresetVariant::Standard,
        timeouts: Timeouts::LINUX,
        layout,
    };
    let mut p = Port::new(
        cfg,
        ArrayMmio::new(),
        HostDma::new(vec![0u8; layout.cmd_list_bytes()], BusAddr(0x10_0000)),
        HostDma::new(vec![0u8; layout.rx_fis_bytes()], BusAddr(0x20_0000)),
        HostDma::new(vec![0u8; layout.cmd_tables_bytes()], BusAddr(0x30_0000)),
    )
    .unwrap();
    p.start_engine();
    p
}

/// The probe a reader inspects with `--emit asm`: one NCQ issue.
#[inline(never)]
pub fn probe_issue(
    port: &mut Port<BenchHal>,
    hal: &BenchHal,
    slot: Slot,
    cmd: &ata::Command,
    seg: &[Segment],
) -> bool {
    port.issue(hal, slot, cmd, seg).is_ok()
}

/// A fake HBA + device: completes `mask` NCQ tags with one SDB FIS.
#[inline(always)]
fn complete_ncq(port: &mut Port<BenchHal>, mask: u32) {
    let fis = SdbFis::encode(0x50, 0, mask, true, false);
    port.rx_fis_mut().bytes_mut()[rx_fis::SDB..rx_fis::SDB + 8].copy_from_slice(&fis.0);
    let sact = port.mmio().word(port_base(0) + PORT_SCR_ACT.offset) & !mask;
    port.mmio()
        .set_word(port_base(0) + PORT_SCR_ACT.offset, sact);
}

fn bench(c: &mut Criterion) {
    let hal = BenchHal::new();
    let seg = [Segment::new(BusAddr(0x40_0000), 4096)];
    let template = ata::read_fpdma(0x1000, 8).unwrap();

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("build_ncq_command", |b| {
        b.iter(|| {
            let cmd = ata::read_fpdma(black_box(0x1234), 8)
                .unwrap()
                .with_tag(black_box(7));
            black_box(H2dFis::encode(&cmd.tf, 0, true))
        });
    });

    g.bench_function("issue_only", |b| {
        let mut p = port();
        b.iter(|| {
            let slot = if let Some(s) = p.reserve() {
                s
            } else {
                p.abort_all();
                p.reserve().unwrap()
            };
            black_box(probe_issue(&mut p, &hal, slot, &template, &seg))
        });
    });

    g.bench_function("issue_complete", |b| {
        let mut p = port();
        b.iter(|| {
            let slot = p.reserve().unwrap();
            p.issue(&hal, slot, &template, &seg).unwrap();
            complete_ncq(&mut p, slot.bit());
            let mut n = 0;
            for c in p.completions(&hal) {
                n += usize::from(c.is_ok());
            }
            black_box(n)
        });
    });

    g.bench_function("completion_scan_32", |b| {
        let mut p = port();
        b.iter(|| {
            for _ in 0..32 {
                let slot = p.reserve().unwrap();
                p.issue(&hal, slot, &template, &seg).unwrap();
            }
            complete_ncq(&mut p, u32::MAX);
            let mut n = 0;
            for c in p.completions(&hal) {
                n += usize::from(c.is_ok());
            }
            black_box(n)
        });
    });

    g.bench_function("poll_empty", |b| {
        let mut p = port();
        b.iter(|| black_box(p.completions(&hal).next().is_none()));
    });

    g.bench_function("poll_idle_with_in_flight", |b| {
        let mut p = port();
        let slot = p.reserve().unwrap();
        p.issue(&hal, slot, &template, &seg).unwrap();
        // PxSACT still has the bit: nothing done.
        b.iter(|| black_box(p.has_completions()));
    });

    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
