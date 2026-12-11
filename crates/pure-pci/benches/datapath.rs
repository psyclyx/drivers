//! The hot paths of a PCI core against a `Hal` with no device behind it:
//! configuration space is an `ArrayMmio` behind `Ecam`, the clock and
//! fences are no-ops.
//!
//! * `ecam_read32`: one configuration read through `Ecam` (`Bdf` to ECAM
//!   offset, bounds check, one load) — what every config access costs.
//! * `find_ext_capability`: walk a function's extended list to the 4th
//!   capability (what every `pci_find_ext_capability()` costs).
//! * `msix_write_message`: retarget one MSI-X vector (mask, three
//!   stores, unmask) — an IRQ affinity change.
//! * `scan_bus`: enumerate one bus of four functions (headers, BAR
//!   sizing, capability walks), the per-bus cost of boot.
//! * `plan_resources`: size every bridge window and assign every BAR of
//!   a 3-port, 12-endpoint hierarchy (pure; no configuration access).

#![allow(missing_docs, clippy::many_single_char_names)]

use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, MsiMsg, MsixTable, NopHal, PciConfig};
use pure_pci::assign::{self, AssignPolicy};
use pure_pci::bus::{Bdf, ConfigSpace, Ecam};
use pure_pci::caps::find_ext_capability;
use pure_pci::ctrl::{Config, Controller};
use pure_pci::topology::Topology;
use pure_pci::wire::bar::BarKind;
use pure_pci::wire::pcie::PortType;
use pure_pci_model::{ModelConfig, PciModel, Spec};
use pure_sim::{BusAddr, Sim};

/// One ECAM bus: 1 MiB.
const BUS_WORDS: usize = (1 << 20) / 4;
type Hal = NopHal<ArrayMmio<64>, HostDma<Vec<u8>>>;

fn ecam_image() -> Box<ArrayMmio<BUS_WORDS>> {
    let m = Box::new(ArrayMmio::<BUS_WORDS>::new());
    for dev in 0..4u8 {
        let base = Bdf::new(0, dev, 0).ecam_offset();
        let w = |o: usize, v: u32| pure_hw::Mmio::write32(&*m, base + o, v);
        w(0x00, 0x10d3_8086);
        w(0x08, 0x0200_0000);
        w(0x34, 0x40);
        w(0x04, 0x0010_0000); // capability list
        w(0x40, 0x0000_1001); // PM -> 0x50
        w(0x50, 0x0002_0010); // PCIe endpoint
        // Extended list: AER -> ACS -> PTM -> L1SS.
        w(0x100, 0x1101_0001);
        w(0x110, 0x1201_000d);
        w(0x120, 0x1301_001f);
        w(0x130, 0x0001_001e);
    }
    m
}

fn bench(c: &mut Criterion) {
    let m = ecam_image();
    let ecam = Ecam::new(&*m, 1);
    let bdf = Bdf::new(0, 2, 0);
    c.bench_function("ecam_read32", |b| {
        b.iter(|| ecam.read32(black_box(bdf), black_box(0x10)));
    });
    let f = ecam.function(bdf);
    c.bench_function("find_ext_capability", |b| {
        b.iter(|| find_ext_capability(&f, black_box(0x001e)));
    });

    let table_regs = ArrayMmio::<{ 64 * 4 }>::new();
    let table = MsixTable::new(&table_regs, 64);
    table.set_masked(5, false);
    let mut d = 0u32;
    c.bench_function("msix_write_message", |b| {
        b.iter(|| {
            d = d.wrapping_add(1);
            table.write_message(
                black_box(5),
                MsiMsg {
                    address: 0xfee0_0000,
                    data: d,
                },
            )
        });
    });

    let hal = Hal::new();
    let ctrl = Controller::new(
        &ecam,
        Config::new(0, 0, pure_pci::assign::HostWindows::default()),
    )
    .unwrap();
    let mut probe = Topology::<8>::new();
    pure_hw::hal::block_on(ctrl.enumerate(&hal, &mut probe), || {}).unwrap();
    assert_eq!(probe.len(), 4);
    c.bench_function("scan_bus", |b| {
        b.iter(|| {
            let mut topo = Topology::<8>::new();
            pure_hw::hal::block_on(ctrl.enumerate(&hal, &mut topo), || {}).unwrap();
            black_box(topo.len())
        });
    });

    // A planning input from the model (setup only, not measured).
    let mut model = PciModel::new(ModelConfig::default());
    let root = model.root();
    for p in 1..=3u8 {
        let rp = model.add(
            root,
            p,
            0,
            Spec::bridge(pure_hw::PciId::new(0x1b36, 0x000c)).pcie(PortType::RootPort, 0, 0, None),
        );
        let up = model.add(
            model.child(rp),
            0,
            0,
            Spec::bridge(pure_hw::PciId::new(0x10b5, 0x8796)).pcie(PortType::Upstream, 0, 0, None),
        );
        for d in 0..4u8 {
            let ds = model.add(
                model.child(up),
                d,
                0,
                Spec::bridge(pure_hw::PciId::new(0x10b5, 0x8796)).pcie(
                    PortType::Downstream,
                    0,
                    0,
                    None,
                ),
            );
            model.add(
                model.child(ds),
                0,
                0,
                Spec::endpoint(pure_hw::PciId::new(0x1b36, 0x0010), 0x01_0802)
                    .bar(0, BarKind::Mem64 { prefetch: false }, 0x4000 << d)
                    .bar(2, BarKind::Mem32 { prefetch: false }, 0x1000)
                    .bar(3, BarKind::Io, 0x20),
            );
        }
    }
    let len = model.ecam_len();
    let sim = Sim::new(model, BusAddr(0));
    sim.set_tracing(false);
    let cfg = Config::new(
        0,
        0xff,
        pure_pci::assign::HostWindows {
            io: Some(pure_pci::wire::Range::new(0x1000, 0xffff)),
            mem: Some(pure_pci::wire::Range::new(0xc000_0000, 0xfebf_ffff)),
            pref: Some(pure_pci::wire::Range::new(0x80_0000_0000, 0xff_ffff_ffff)),
            pref_is_64: true,
        },
    );
    let sctrl = Controller::new(Ecam::with_len(sim.mmio(), len), cfg).unwrap();
    let mut scanned = Topology::<64>::new();
    sim.run(sctrl.enumerate(&sim, &mut scanned)).unwrap();
    assert_eq!(scanned.len(), 3 + 3 + 12 + 12);
    c.bench_function("plan_resources", |b| {
        b.iter(|| {
            let mut t = scanned.clone();
            assign::release(&mut t);
            assign::size_bridges(&mut t, &AssignPolicy::LINUX);
            let out = assign::assign(&mut t, &cfg.host);
            assert_eq!(out.failed, 0);
            black_box(out.assigned)
        });
    });
    let _ = PciConfig::read32(&f, 0);
}

criterion_group!(benches, bench);
criterion_main!(benches);
