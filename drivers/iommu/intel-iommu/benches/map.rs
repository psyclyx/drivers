//! The DMA-API-path cost against `NopHal`, `HostDma` and a register array
//! with no unit behind it: map and unmap of one 4 KiB page (tables
//! already present), of a 2 MiB large page, a software translation, and a
//! queued IOTLB invalidation submit (two descriptors, one `IQT` store).

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal};
use intel_iommu::ctrl::{Timeouts, Unit};
use intel_iommu::regs::{Cap, Ecap, Ver};
use intel_iommu::wire::{Caps, Flush};
use intel_iommu::{Domain, InvQueue, Perms, Quirks};

type Pool = HostDma<Vec<u8>>;

fn unit() -> Unit {
    let cap = Cap(0)
        .with(Cap::ND, 6)
        .with(Cap::SAGAW, 0b0110)
        .with(Cap::MGAW, 47)
        .with(Cap::SLLPS, 0b11)
        .with(Cap::PSI, 1)
        .with(Cap::MAMV, 18)
        .with(Cap::CM, 1);
    Unit::new(
        Caps::new(Ver(0x10), cap, Ecap(0).with(Ecap::QI, 1)),
        Quirks::NONE,
    )
}

/// What a reader inspects with `cargo asm`: one page mapped and unmapped.
#[inline(never)]
pub fn probe_map_unmap(dom: &mut Domain<Pool>, hal: &NopHal, iova: u64, pa: u64) -> Flush {
    let a = dom.map(hal, iova, pa, 4096, Perms::RW).unwrap();
    let b = dom.unmap(iova, 4096).unwrap();
    a.merge(b, &unit().caps)
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let unit = unit();
    let mut dom = Domain::new(
        HostDma::new(vec![0; 64 * 4096], BusAddr(0x100_0000)),
        2,
        &unit,
    )
    .unwrap();
    // Build the tables once so the loop measures leaf work.
    let _ = dom.map(&hal, 0x1000, 0x8000_0000, 4096, Perms::RW).unwrap();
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
    g.bench_function("translate", |b| {
        b.iter(|| black_box(dom.translate(black_box(0x1234)).unwrap()));
    });
    g.finish();

    let regs = ArrayMmio::<64>::new();
    let mut q = InvQueue::new(
        &regs,
        HostDma::new(vec![0u8; 4096], BusAddr(0x200_0000)),
        HostDma::new(vec![0u8; 4], BusAddr(0x300_0000)),
        &unit,
        Timeouts::LINUX,
    )
    .unwrap();
    let flush = Flush::unmapped(&unit.caps, 2, 0x2000, 0x2fff);
    let mut g = c.benchmark_group("queue");
    g.throughput(Throughput::Elements(1));
    g.bench_function("submit_psi", |b| {
        b.iter(|| {
            // Pretend the unit fetched everything: IQH = IQT.
            let tail = regs.read32(0x88);
            regs.write32(0x80, tail);
            black_box(q.submit(&hal, &flush).unwrap())
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);

use hw::Mmio as _;
