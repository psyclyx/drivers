//! The DMA-API-path cost against `NopHal`, `HostDma` and a register array
//! with no IOMMU behind it: map and unmap of one 4 KiB page (tables
//! already present), of a 2 MiB page and of a 64 KiB next-level-7 page, a
//! software translation, and a command submission (an
//! `INVALIDATE_IOMMU_PAGES` and its `COMPLETION_WAIT`, one tail store).

#![allow(missing_docs)]

use amd_iommu::ctrl::{Timeouts, Unit};
use amd_iommu::wire::{Features, Flush, Perms};
use amd_iommu::{CmdBuffer, Domain};
use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, Mmio as _, NopHal};

type Pool = HostDma<Vec<u8>>;

fn unit() -> Unit {
    Unit {
        features: Features::new(2 << 10),
        np_cache: false,
        last_devid: 0xff,
        va_bits: Some(64),
    }
}

/// What a reader inspects with `cargo asm`: one page mapped and unmapped.
#[inline(never)]
pub fn probe_map_unmap(dom: &mut Domain<Pool>, hal: &NopHal, iova: u64, pa: u64) -> Flush {
    let _ = dom.map(hal, iova, pa, 4096, Perms::RW).unwrap();
    dom.unmap(iova, 4096).unwrap()
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let unit = unit();
    let mut dom = Domain::new(
        HostDma::new(vec![0; 64 * 4096], BusAddr(0x100_0000)),
        2,
        3,
        &unit,
    )
    .unwrap();
    // Build the tables once so the loop measures leaf work.
    let _ = dom.map(&hal, 0x1000, 0x8000_0000, 4096, Perms::RW).unwrap();
    let _ = dom
        .map(&hal, 0x5000_0000, 0x8000_0000, 4096, Perms::RW)
        .unwrap();
    let mut g = c.benchmark_group("domain");
    g.throughput(Throughput::Elements(1));
    g.bench_function("map_unmap_4k", |b| {
        b.iter(|| black_box(probe_map_unmap(&mut dom, &hal, 0x2000, 0x9000_0000)));
    });
    g.bench_function("map_unmap_2m", |b| {
        b.iter(|| {
            let f = dom
                .map(&hal, 0x4000_0000, 0x4000_0000, 2 << 20, Perms::RW)
                .unwrap();
            let _ = black_box(f);
            black_box(dom.unmap(0x4000_0000, 2 << 20).unwrap())
        });
    });
    g.bench_function("map_unmap_64k", |b| {
        b.iter(|| {
            let f = dom
                .map(&hal, 0x5001_0000, 0x4001_0000, 64 << 10, Perms::RW)
                .unwrap();
            let _ = black_box(f);
            black_box(dom.unmap(0x5001_0000, 64 << 10).unwrap())
        });
    });
    g.bench_function("translate", |b| {
        b.iter(|| black_box(dom.translate(black_box(0x1234)).unwrap()));
    });
    g.finish();

    let regs = ArrayMmio::<2064>::new();
    let mut q = CmdBuffer::new(
        &regs,
        HostDma::new(vec![0u8; 8192], BusAddr(0x200_0000)),
        HostDma::new(vec![0u8; 8], BusAddr(0x300_0000)),
        Timeouts::LINUX,
    )
    .unwrap();
    let flush = Flush::pages(2, 0x2000, 0x2fff, false, false);
    let mut g = c.benchmark_group("cmdbuf");
    g.throughput(Throughput::Elements(1));
    g.bench_function("submit_pages", |b| {
        b.iter(|| {
            // Pretend the IOMMU fetched everything: CMD_HEAD = CMD_TAIL.
            let tail = regs.read32(0x2008);
            regs.write32(0x2000, tail);
            black_box(q.submit(&hal, &flush).unwrap())
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
