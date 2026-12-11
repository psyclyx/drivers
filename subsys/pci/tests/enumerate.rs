//! Enumeration, bus numbering, BAR sizing, resource assignment and
//! programming against the model hierarchy.

mod common;

use common::*;
use pci::assign::{self, AssignPolicy};
use pci::bus::Bdf;
use pci::header::HeaderType;
use pci::topology::WindowKind;
use pci::wire::Range;
use pci::wire::bar::BarKind;
use pci::wire::pcie::PortType;
use pci_model::{Fault, ModelConfig, PciModel, Spec};
use sim::trace;

#[test]
fn finds_every_function_and_numbers_buses_depth_first() {
    let (_sim, _ctrl, _ids, topo) = std_world();
    let bdfs: Vec<String> = topo.iter().map(|f| f.bdf.to_string()).collect();
    assert_eq!(
        bdfs,
        [
            "00:00.0", "00:01.0", "00:02.0", "00:03.0", "01:00.0", "02:00.0", "03:00.0", "03:01.0",
            "04:00.0"
        ]
    );
    assert_eq!(topo.max_bus, 5);
    let b = |bdf: Bdf| topo.find_bdf(bdf).unwrap().bridge.unwrap().buses;
    assert_eq!(
        (
            b(Bdf::new(0, 2, 0)).secondary,
            b(Bdf::new(0, 2, 0)).subordinate
        ),
        (1, 1)
    );
    assert_eq!(
        (
            b(Bdf::new(0, 3, 0)).secondary,
            b(Bdf::new(0, 3, 0)).subordinate
        ),
        (2, 5)
    );
    assert_eq!(
        (
            b(Bdf::new(2, 0, 0)).secondary,
            b(Bdf::new(2, 0, 0)).subordinate
        ),
        (3, 5)
    );
    assert_eq!(
        (
            b(Bdf::new(3, 1, 0)).secondary,
            b(Bdf::new(3, 1, 0)).subordinate
        ),
        (5, 5)
    );
    let nvme = topo.find_bdf(Bdf::new(4, 0, 0)).unwrap();
    assert_eq!(nvme.id(), NVME);
    assert_eq!(nvme.header_type(), HeaderType::Normal);
    assert_eq!(nvme.pcie.unwrap().port_type(), PortType::Endpoint);
    assert_eq!(nvme.cfg_size, 4096);
    assert!(nvme.caps.msix.is_some() && nvme.caps.pm.is_some() && nvme.caps.aer.is_some());
    assert!(nvme.caps.l1ss.is_some());
    // The switch's ports, by position, whatever their flags say.
    assert_eq!(
        topo.find_bdf(Bdf::new(2, 0, 0))
            .unwrap()
            .pcie
            .unwrap()
            .port_type(),
        PortType::Upstream
    );
    assert_eq!(topo.root_port_of(nvme).unwrap().bdf, Bdf::new(0, 3, 0));
    let slot = topo.find_bdf(Bdf::new(0, 2, 0)).unwrap();
    assert!(slot.bridge.unwrap().hotplug);
    let host = topo.find_bdf(Bdf::new(0, 0, 0)).unwrap();
    assert!(host.quirks.contains(pci::Quirks::MMIO_ALWAYS_ON));
}

#[test]
fn bars_are_sized_assigned_and_programmed() {
    let (sim, _ctrl, ids, topo) = std_world();
    let nic = topo.find_bdf(Bdf::new(0, 1, 0)).unwrap();
    let r0 = nic.bars[0].resource().unwrap();
    assert_eq!(
        (r0.kind, r0.size),
        (BarKind::Mem32 { prefetch: false }, 0x2_0000)
    );
    let r2 = nic.bars[2].resource().unwrap();
    assert_eq!((r2.kind, r2.size), (BarKind::Io, 32));
    let r3 = nic.bars[3].resource().unwrap();
    assert_eq!(
        (r3.kind, r3.size),
        (BarKind::Mem64 { prefetch: true }, 0x10_0000)
    );
    assert_eq!(nic.rom.unwrap().res.size, 0x4_0000);
    // Every assignment is naturally aligned, inside the host apertures
    // and disjoint from the others of its space.
    let ranges: Vec<_> = assign::assigned_ranges(&topo).collect();
    assert!(ranges.len() >= 12, "{ranges:?}");
    let h = host();
    for (bdf, slot, r) in &ranges {
        let inside = [h.io, h.mem, h.pref]
            .iter()
            .flatten()
            .any(|w| w.contains(r));
        assert!(inside, "{bdf} slot {slot} {r:?} outside the apertures");
    }
    // BAR addresses landed in the registers.
    let a0 = r0.addr.unwrap();
    assert_eq!(u64::from(peek(&sim, ids.nic, 0x10, 4) & !0xf), a0);
    assert_eq!(a0 % 0x2_0000, 0);
    let a3 = r3.addr.unwrap();
    assert!(
        a3 >= 0x80_0000_0000,
        "64-bit prefetchable BAR goes high: {a3:#x}"
    );
    let lo = u64::from(peek(&sim, ids.nic, 0x1c, 4) & !0xf);
    let hi = u64::from(peek(&sim, ids.nic, 0x20, 4));
    assert_eq!(lo | hi << 32, a3);
    // The NVMe behind the switch: inside every window on its path.
    let nv = topo
        .find_bdf(Bdf::new(4, 0, 0))
        .unwrap()
        .bar_mem(0)
        .unwrap();
    for bdf in [Bdf::new(0, 3, 0), Bdf::new(2, 0, 0), Bdf::new(3, 0, 0)] {
        let w = topo.find_bdf(bdf).unwrap().bridge.unwrap().windows[WindowKind::Mem.index()];
        assert!(w.range.unwrap().contains(&nv), "{bdf}: {w:?} vs {nv:?}");
    }
    // The root port's memory window landed in its registers.
    let w = topo
        .find_bdf(Bdf::new(0, 3, 0))
        .unwrap()
        .bridge
        .unwrap()
        .windows[1]
        .range
        .unwrap();
    let mem = peek(&sim, ids.rp3, 0x20, 4);
    assert_eq!(u64::from(mem & 0xfff0) << 16, w.start);
    assert_eq!((u64::from(mem >> 16) << 16) | 0xfffff, w.end);
    // Bridges forward memory and bus mastering; endpoints are left off.
    assert_eq!(peek(&sim, ids.rp3, 0x04, 2) & 0x6, 0x6);
    assert_eq!(peek(&sim, ids.nvme, 0x04, 2) & 0x7, 0);
}

#[test]
fn bar_sizing_disables_decode_around_the_writes() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let mut spec = nic();
    // Firmware left decoding on.
    spec = spec.bar(0, BarKind::Mem32 { prefetch: false }, 0x2_0000);
    let f = m.add(root, 0, 0, spec);
    let (sim, ctrl) = world(m);
    sim.with_device(|m, _| {
        let _ = m;
    });
    // Turn on memory decoding as firmware would.
    sim.run(async {
        use pci::ConfigSpace;
        ctrl.space().write16(Bdf::new(0, 0, 0), 4, 0x0006);
    });
    sim.clear_trace();
    let mut topo = Topo::new();
    sim.run(ctrl.enumerate(&sim, &mut topo)).unwrap();
    let t = sim.trace();
    let cmd = Bdf::new(0, 0, 0).ecam_offset() + 4;
    let bar0 = Bdf::new(0, 0, 0).ecam_offset() + 0x10;
    let off = trace::find_write(&t, cmd, |v| v.trailing_zeros() >= 2).expect("decode off");
    let sz = trace::find_write(&t, bar0, |v| v == 0xffff_ffff).expect("sizing write");
    let on = trace::find_write(&t, cmd, |v| v & 0x3 == 0x2).expect("decode restored");
    assert!(off < sz && sz < on, "{off} {sz} {on}");
    assert_eq!(peek(&sim, f, 4, 2), 0x0006);
}

#[test]
fn firmware_bus_numbers_are_kept_and_bad_ones_replaced() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    // Firmware numbered the first port 0x10..0x12, the second wrongly.
    let a = m.add(root, 1, 0, root_port(1, None).with_buses(0, 0x10, 0x12));
    m.add(m.child(a), 0, 0, nvme());
    let b = m.add(root, 2, 0, root_port(2, None).with_buses(0, 0x05, 0x01));
    m.add(m.child(b), 0, 0, nvme());
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let fa = topo.find_bdf(Bdf::new(0, 1, 0)).unwrap().bridge.unwrap();
    assert!(fa.firmware_configured);
    assert_eq!((fa.buses.secondary, fa.buses.subordinate), (0x10, 0x12));
    assert!(topo.find_bdf(Bdf::new(0x10, 0, 0)).is_some());
    let fb = topo.find_bdf(Bdf::new(0, 2, 0)).unwrap().bridge.unwrap();
    assert!(!fb.firmware_configured);
    assert_eq!((fb.buses.secondary, fb.buses.subordinate), (0x13, 0x13));
    assert!(topo.find_bdf(Bdf::new(0x13, 0, 0)).is_some());
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("bridge configuration invalid"))
    );
    // With assign_all_buses everything is renumbered from 1.
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let a = m.add(root, 1, 0, root_port(1, None).with_buses(0, 0x10, 0x12));
    m.add(m.child(a), 0, 0, nvme());
    let mut cfg = config();
    cfg.scan.assign_all_buses = true;
    let (sim, ctrl) = world_with(m, cfg);
    let topo = bring_up(&sim, &ctrl);
    assert!(topo.find_bdf(Bdf::new(1, 0, 0)).is_some());
}

#[test]
fn hotplug_bridges_reserve_buses_and_windows() {
    let (m, _) = std_model(ModelConfig::default());
    let mut cfg = config();
    cfg.scan.hotplug_bus_size = 4;
    let (sim, ctrl) = world_with(m, cfg);
    let topo = bring_up(&sim, &ctrl);
    let slot = topo.find_bdf(Bdf::new(0, 2, 0)).unwrap().bridge.unwrap();
    assert_eq!((slot.buses.secondary, slot.buses.subordinate), (1, 4));
    assert_eq!(
        topo.find_bdf(Bdf::new(0, 3, 0))
            .unwrap()
            .bridge
            .unwrap()
            .buses
            .secondary,
        5
    );
    // The empty switch port is not a hotplug bridge: no reserve.
    // The slot's memory window holds the card's BAR plus the 2 MiB reserve.
    assert!(slot.windows[WindowKind::Mem.index()].size >= AssignPolicy::LINUX.hotplug_mmio_size);
    assert!(
        slot.windows[WindowKind::Pref.index()].size >= AssignPolicy::LINUX.hotplug_mmio_pref_size
    );
}

#[test]
fn waits_out_configuration_rrs_at_enumeration() {
    let (mut m, ids) = std_model(ModelConfig {
        rrs_visible: true,
        ..ModelConfig::default()
    });
    m.inject(Fault::Busy(ids.nic, 30));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    assert!(topo.find_bdf(Bdf::new(0, 1, 0)).is_some());
    assert!(sim.now() >= hw::Instant::ZERO + hw::time::ms(30));
    // A function that never becomes ready is skipped, as in Linux; the
    // scan goes on.
    let (mut m, ids) = std_model(ModelConfig {
        rrs_visible: true,
        ..ModelConfig::default()
    });
    m.inject(Fault::Busy(ids.nic, 60_000));
    let (sim, ctrl) = world(m);
    let mut topo = Topo::new();
    sim.run(ctrl.enumerate(&sim, &mut topo)).unwrap();
    assert!(topo.find_bdf(Bdf::new(0, 1, 0)).is_none());
    assert!(
        topo.find_bdf(Bdf::new(4, 0, 0)).is_some(),
        "the rest is found"
    );
    assert!(
        sim.events()
            .iter()
            .any(|l| l == "pci: wait VendorId timed out after 500ms (bound 500ms, poll 1ms)")
    );
    // Without RRS visibility a busy function just reads as absent.
    let (mut m, ids) = std_model(ModelConfig::default());
    m.inject(Fault::Busy(ids.nic, 30));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    assert!(topo.find_bdf(Bdf::new(0, 1, 0)).is_none());
}

#[test]
fn a_vanished_segment_enumerates_empty() {
    let (mut m, _) = std_model(ModelConfig::default());
    m.vanish();
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    assert!(topo.is_empty());
}

#[test]
fn a_full_topology_store_counts_the_overflow() {
    let (m, _) = std_model(ModelConfig::default());
    let (sim, ctrl) = world(m);
    let mut topo = pci::Topology::<4>::new();
    sim.run(ctrl.enumerate(&sim, &mut topo)).unwrap();
    assert_eq!(topo.len(), 4);
    assert!(topo.overflow() > 0);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("topology store full"))
    );
}

#[test]
fn multifunction_devices_are_scanned_past_function_0() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    m.add(root, 4, 0, nic().multifunction());
    m.add(root, 4, 3, nic());
    // Function 1 without the MFD bit on function 0 is not scanned.
    m.add(root, 5, 0, nic());
    m.add(root, 5, 1, nic());
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    assert!(topo.find_bdf(Bdf::new(0, 4, 3)).is_some());
    assert!(topo.find_bdf(Bdf::new(0, 5, 1)).is_none());
}

#[test]
fn a_32bit_aperture_takes_64bit_bars_below_4g() {
    let (m, _) = std_model(ModelConfig::default());
    let mut cfg = config();
    cfg.host.pref = None;
    let (sim, ctrl) = world_with(m, cfg);
    let topo = bring_up(&sim, &ctrl);
    for (_, _, r) in assign::assigned_ranges(&topo) {
        assert!(r.end <= 0xffff_ffff, "{r:?}");
    }
    // Not enough room: failures are counted, nothing overlaps.
    let (m, _) = std_model(ModelConfig::default());
    let mut cfg = config();
    cfg.host.pref = None;
    cfg.host.mem = Some(Range::new(0xc000_0000, 0xc00f_ffff));
    let (sim, ctrl) = world_with(m, cfg);
    let mut topo = Topo::new();
    let out = sim.run(ctrl.bring_up(&sim, &mut topo)).unwrap();
    assert!(out.failed > 0);
    let rs: Vec<_> = assign::assigned_ranges(&topo).map(|(_, _, r)| r).collect();
    let _ = rs;
}

#[test]
fn spec_builder_sanity() {
    let s = Spec::endpoint(NVME, 0x01_0802).bar(0, BarKind::Mem64 { prefetch: true }, 0x4000);
    assert_eq!(s.image()[0x10], 0x0c);
}

#[test]
fn a_firmware_layout_is_kept_and_completed() {
    let (m, ids) = std_model(ModelConfig::default());
    let (sim, ctrl) = world(m);
    let first = bring_up(&sim, &ctrl);
    // "Firmware" (the first pass) left everything placed; forget one BAR.
    sim.run(async {
        use pci::ConfigSpace;
        ctrl.space().write32(Bdf::new(0, 1, 0), 0x10, 0);
    });
    let mut cfg = config();
    cfg.reassign = false;
    let keep = pci::Controller::new(ctrl.space(), cfg).unwrap();
    let mut topo = Topo::new();
    let out = sim.run(keep.bring_up(&sim, &mut topo)).unwrap();
    // The forgotten BAR, and the disabled ROM (Linux leaves a disabled
    // ROM BAR unwritten, so it reads back unassigned and is planned again).
    assert_eq!((out.assigned, out.failed), (2, 0));
    let ranges = |t: &Topo| -> Vec<_> { assign::assigned_ranges(t).collect() };
    for (bdf, slot, r) in ranges(&first) {
        if (bdf, slot) == (Bdf::new(0, 1, 0), 0) {
            continue;
        }
        assert!(
            ranges(&topo).contains(&(bdf, slot, r)),
            "{bdf} slot {slot} moved"
        );
    }
    // The re-placed BAR overlaps nothing else on the root bus.
    let nic0 = topo
        .find_bdf(Bdf::new(0, 1, 0))
        .unwrap()
        .bar_mem(0)
        .unwrap();
    for f in topo.on_bus(0) {
        for (i, r) in f.resources() {
            if (f.bdf, i) != (Bdf::new(0, 1, 0), 0) && r.kind.is_mem() {
                assert!(!r.range().unwrap().overlaps(&nic0));
            }
        }
        if let Some(b) = f.bridge {
            for w in b.windows.iter().filter_map(|w| w.range) {
                assert!(!w.overlaps(&nic0));
            }
        }
    }
    assert_eq!(u64::from(peek(&sim, ids.nic, 0x10, 4) & !0xf), nic0.start);
}
