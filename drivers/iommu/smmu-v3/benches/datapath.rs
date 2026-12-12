//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences are no-ops. What remains is the
//! driver's own work:
//!
//! * `cmdq_submit`: one `CFGI_STE` + `CMD_SYNC` copied into the ring,
//!   synced, fenced, one `CMDQ_PROD` store (the array's `CMDQ_CONS` follows
//!   by hand, as an SMMU would);
//! * `map_unmap_4k`: one 4 KiB mapping installed in existing tables and
//!   removed again (a walk, one leaf store, the invalidation request);
//! * `encode_*`: building an STE, a CD, a TLBI range plan.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, Mmio, NopHal};
use iommu::Prot;
use smmu_v3::regs::ARM_SMMU_CMDQ_CONS;
use smmu_v3::wire::cd::{MAIR, Tcr};
use smmu_v3::wire::ste::{CdTablePtr, S1Dss, StreamOpts};
use smmu_v3::wire::tlbi::{Request, Tlbi};
use smmu_v3::{
    Caps, Cd, Cmd, CmdQueue, Domain, DomainConfig, Firmware, IdRegs, Options, Ste, Timeouts,
};

type Mem = HostDma<Vec<u8>>;
/// `0x100` bytes of page-0 registers cover the queue indices.
type Regs = ArrayMmio<64>;

const QEMU: IdRegs = IdRegs {
    idr0: 0x0d44_101b,
    idr1: 0x0273_0010,
    idr3: 0x0000_1414,
    idr5: 0x0000_0074,
    iidr: 0,
};

fn caps() -> Caps {
    Caps::decode(
        QEMU,
        &Firmware {
            coherent: true,
            ..Firmware::default()
        },
        Options::NONE,
    )
    .unwrap()
}

/// The probe a reader inspects with `--emit asm`: one submit.
#[inline(never)]
pub fn probe_submit(q: &mut CmdQueue<&Regs, Mem>, hal: &NopHal, c: Cmd) -> bool {
    q.submit(hal, [c].into_iter(), true).is_ok()
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let caps = caps();
    let regs = Regs::new();
    let mut q = CmdQueue::new(
        &regs,
        HostDma::new(vec![0; 4096], BusAddr(0x1_0000)),
        &caps,
        Timeouts::LINUX.sync,
    )
    .unwrap();
    c.bench_function("cmdq_submit", |b| {
        b.iter(|| {
            let ok = probe_submit(&mut q, &hal, black_box(Cmd::cfgi_ste(0x18, true)));
            // The "SMMU" consumes everything at once.
            regs.write(ARM_SMMU_CMDQ_CONS, q.prod());
            ok
        });
    });

    let cfg = DomainConfig::s1(&caps, 1).unwrap();
    let mut dom: Domain<Mem, 8> =
        Domain::new(HostDma::new(vec![0; 4096], BusAddr(0x10_0000)), cfg).unwrap();
    for i in 1..8u64 {
        assert!(
            dom.give(HostDma::new(vec![0; 4096], BusAddr(0x10_0000 + i * 0x1000)))
                .is_ok()
        );
    }
    // Leave the tables in place: map a neighbour that stays.
    dom.map(&hal, 0x4000_0000, 0x8000_0000, 4096, Prot::READ)
        .unwrap();
    c.bench_function("map_unmap_4k", |b| {
        b.iter(|| {
            dom.map(
                &hal,
                black_box(0x4000_1000),
                0x8000_1000,
                4096,
                Prot::READ | Prot::WRITE,
            )
            .unwrap();
            let f = dom.unmap(black_box(0x4000_1000), 4096).unwrap();
            dom.flushed(f);
        });
    });

    let o = StreamOpts::default();
    c.bench_function("encode_ste_cd", |b| {
        b.iter(|| {
            let s = Ste::cdtable(
                CdTablePtr {
                    addr: black_box(0x1000),
                    s1fmt: 0,
                    s1cdmax: 0,
                },
                S1Dss::Ssid0,
                false,
                &o,
            );
            let cd = Cd::s1(
                black_box(1),
                Tcr::s1_4k(48, 44, true).unwrap(),
                0x2000,
                MAIR,
                false,
            );
            (s, cd)
        });
    });
    c.bench_function("encode_tlbi_range", |b| {
        b.iter(|| {
            let r = Request {
                asid: 1,
                iova: black_box(0x5000),
                size: black_box(33 * 4096),
                leaf_size: 4096,
                leaf: true,
                uniform: true,
            };
            Tlbi::plan(&r, true)
        });
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
