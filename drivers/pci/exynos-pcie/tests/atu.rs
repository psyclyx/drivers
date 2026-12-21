//! iATU and configuration-space routing, including the PCI subsystem.
mod common;
use common::{
    HIGH, ID, INBOUND, MEMORY, MSI, VIEW, bring_up, check_stop, config, endpoint, idle, world,
    world_with,
};
use exynos_pcie::{
    Aperture, Config,
    Direction::{Inbound, Outbound},
    Error, Invalid, Region, State, Wait,
    regs::dbi,
};
use exynos_pcie_model::{DBI, Fault, ModelConfig, resources};
use hw::{PciConfig, PciId};
use pci::{Bdf, ConfigSpace, Topology, assign::HostWindows, wire::Range};
use pci_model::Spec;

#[test]
fn window_geometry_and_coverage() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    assert_eq!(h.window(Outbound, 1), Some(MEMORY));
    assert_eq!(h.window(Inbound, 0), Some(INBOUND));
    assert_eq!(h.memory(MEMORY.target + 1, 4), Some(MEMORY.base + 1));
    assert_eq!(h.memory(HIGH.target, HIGH.size), Some(HIGH.base));
    assert_eq!(h.memory(HIGH.target + 1, HIGH.size), None);
    s.with_device(|m, _| {
        assert_eq!(
            m.translate(Outbound, 1, MEMORY.base + 0x123),
            Some(MEMORY.target + 0x123)
        );
        assert_eq!(m.translate(Outbound, 1, MEMORY.base + MEMORY.size), None);
        assert_eq!(
            m.translate(Inbound, 0, 1 << 32),
            Some(INBOUND.target + 0x10_0000)
        );
        assert_eq!(m.get(DBI, dbi::PREFETCH_BASE), 16);
    });
    check_stop(&s, &mut h);
}
#[test]
fn reject_malformed_apertures_before_programming() {
    for bad in [
        Region { size: 0, ..MEMORY },
        Region { size: 1, ..MEMORY },
        Region {
            base: MEMORY.base + 8,
            ..MEMORY
        },
        Region {
            target: MEMORY.target + 2,
            ..MEMORY
        },
        Region {
            target: 0xffff_f000,
            ..MEMORY
        },
        Region {
            base: !4095,
            ..MEMORY
        },
        Region {
            target: !4095,
            ..MEMORY
        },
    ] {
        assert_eq!(
            Config {
                outbound: &[bad],
                ..config()
            }
            .validate(),
            Err(Error::Invalid(Invalid::Region))
        );
    }
    let c = config();
    assert_eq!(
        Config {
            config: Aperture {
                base: MEMORY.base,
                ..VIEW
            },
            ..c
        }
        .validate(),
        Err(Error::Invalid(Invalid::Overlap))
    );
    assert_eq!(
        Config {
            granularity: 20,
            ..c
        }
        .validate(),
        Err(Error::Invalid(Invalid::Region))
    );
    assert_eq!(
        Config {
            outbound_count: 2,
            ..c
        }
        .validate(),
        Err(Error::Invalid(Invalid::Index))
    );
    assert_eq!(
        Config {
            inbound_count: 9,
            ..c
        }
        .validate(),
        Err(Error::Invalid(Invalid::Index))
    );
    assert_eq!(
        Config {
            outbound: &[
                MEMORY,
                Region {
                    target: MEMORY.target,
                    ..HIGH
                }
            ],
            ..c
        }
        .validate(),
        Err(Error::Invalid(Invalid::Overlap))
    );
}
#[test]
fn dynamic_windows_close_and_recovery_replays_last_committed_values() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    let new = Region {
        base: 0x1_7200_0000,
        target: 0x5200_0000,
        size: 0x10_0000,
    };
    for (index, region, error) in [
        (0, new, Invalid::Index),
        (5, new, Invalid::Index),
        (3, MEMORY, Invalid::Overlap),
    ] {
        assert_eq!(
            s.run(h.set_window(&s, Outbound, index, Some(region))),
            Err(Error::Invalid(error))
        );
    }
    assert_eq!(h.state(), State::Running);
    s.run(h.set_window(&s, Outbound, 3, Some(new))).unwrap();
    s.run(h.set_window(&s, Inbound, 0, None)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.translate(Outbound, 3, new.base), Some(new.target));
        assert_eq!(m.translate(Inbound, 0, INBOUND.base), None);
        m.inject(Fault::Atu(Outbound, 3));
    });
    let replacement = Region {
        target: 0x5300_0000,
        ..new
    };
    assert!(matches!(
        s.run(h.set_window(&s, Outbound, 3, Some(replacement))),
        Err(Error::Timeout {
            waiting_for: Wait::Atu,
            ..
        })
    ));
    assert_eq!(h.state(), State::Failed);
    s.with_device(|m, _| m.clear());
    s.run(h.recover(&s, &mut resources(&s))).unwrap();
    assert_eq!(h.window(Outbound, 3), Some(new));
    s.with_device(|m, _| assert_eq!(m.translate(Outbound, 3, new.base), Some(new.target)));
    s.run(h.set_window(&s, Outbound, 3, None)).unwrap();
    assert_eq!(h.memory(new.target, 4), None);
    check_stop(&s, &mut h);
}
#[test]
fn initial_enable_latch_has_a_deadline() {
    let (s, mut h) = world();
    s.with_device(|m, _| m.inject(Fault::Atu(Inbound, 0)));
    assert!(matches!(
        s.run(h.start(&s, &mut resources(&s))),
        Err(Error::Timeout {
            waiting_for: Wait::Atu,
            ..
        })
    ));
    idle(&s);
}
#[test]
fn route_nonzero_bus_native_widths_and_switch() {
    let c = Config {
        primary: 7,
        last: 10,
        ..config()
    };
    let (s, mut h) = world_with(&c, ModelConfig::default());
    let id = PciId::new(0x4321, 0x1234);
    s.with_device(|m, _| {
        let bridge = m.attach(Spec::bridge(id).with_buses(8, 9, 10).multifunction());
        let bus = m.downstream();
        bus.add(
            bus.root(),
            0,
            1,
            Spec::endpoint(ID, 0).vendor_reg(0x48, 0x0102_0304, u32::MAX),
        );
        bus.add(bus.child(bridge), 5, 0, endpoint());
    });
    bring_up(&s, &mut h);
    {
        let bus = h.bus().unwrap();
        assert_eq!(bus.read32(bus.root(), 0), c.port.id());
        assert_eq!(bus.read32(bus.endpoint(), 0), 0x1234_4321);
        let direct = bus.endpoint().with_func(1);
        assert_eq!(bus.read32(direct, 0x48), 0x0102_0304);
        bus.write8(direct, 0x49, 0xaa);
        bus.write16(direct, 0x4a, 0x5555);
        assert_eq!(bus.read32(direct, 0x48), 0x5555_aa04);
        let switched = Bdf::new(9, 5, 0);
        assert_eq!(PciId::read_from(&bus.function(switched)), ID);
        assert_eq!(bus.read16(bus.endpoint(), 0), 0x4321);
        assert_eq!(bus.read8(bus.root(), 0xe), 1);
        for invalid in [
            Bdf::new(8, 1, 0),
            Bdf::new(7, 0, 1),
            Bdf::new(11, 0, 0),
            Bdf::new(1, 0, 0),
            Bdf {
                bus: 8,
                dev: 0,
                func: 8,
            },
            Bdf {
                bus: 9,
                dev: 32,
                func: 0,
            },
        ] {
            assert_eq!(bus.read32(invalid, 0), u32::MAX);
            bus.write32(invalid, 0x48, 0);
        }
        assert_eq!(bus.read16(direct, 1), u16::MAX);
        assert_eq!(bus.read32(direct, 4096), u32::MAX);
        assert_eq!(bus.read32(direct, 0x48), 0x5555_aa04);
        s.with_device(|m, _| m.link_down());
        assert_eq!(bus.read32(direct, 0), u32::MAX);
        assert_ne!(bus.read32(bus.root(), 0), u32::MAX);
    }
    check_stop(&s, &mut h);
}
#[test]
fn size_and_assign_32_and_64_bit_bars() {
    let (s, mut h) = world();
    s.with_device(|m, _| m.attach(endpoint()));
    bring_up(&s, &mut h);
    let bdf = h.bus().unwrap().endpoint();
    for index in [1, 3, 6] {
        assert_eq!(
            h.assign_bar(bdf, index, MEMORY.target),
            Err(Error::Invalid(Invalid::Bar))
        );
    }
    assert_eq!(
        h.assign_bar(bdf, 0, MEMORY.target + 0x100),
        Err(Error::Invalid(Invalid::Bar))
    );
    assert_eq!(
        h.assign_bar(bdf, 0, HIGH.target),
        Err(Error::Invalid(Invalid::Bar))
    );
    assert_eq!(
        h.assign_bar(bdf, 0, 0x2000),
        Err(Error::Invalid(Invalid::Region))
    );
    assert_eq!(
        h.assign_bar(bdf, 0, MEMORY.target),
        Ok(Aperture {
            base: MEMORY.base,
            size: 4096
        })
    );
    assert_eq!(
        h.assign_bar(bdf, 2, HIGH.target),
        Ok(Aperture {
            base: HIGH.base,
            size: 65536
        })
    );
    let bus = h.bus().unwrap();
    assert_eq!(bus.read32(bdf, 0x10), MEMORY.target as u32);
    assert_eq!(bus.read32(bdf, 0x18), 12);
    assert_eq!(bus.read32(bdf, 0x1c), 16);
    check_stop(&s, &mut h);
}

#[test]
fn pci_core_scans_programs_and_enables_endpoint_msi() {
    let (s, mut h) = world();
    s.with_device(|m, _| m.attach(endpoint()));
    bring_up(&s, &mut h);
    let lease = h.allocate_msi(0, 8).unwrap();
    let msg = lease.message(0).unwrap();
    assert_eq!(msg.address, MSI.address.0);
    let mut topo = Topology::<8>::new();
    let windows = HostWindows {
        io: None,
        mem: Some(Range::new(MEMORY.target, MEMORY.target + MEMORY.size - 1)),
        pref: Some(Range::new(HIGH.target, HIGH.target + HIGH.size - 1)),
        pref_is_64: true,
    };
    {
        let bus = h.bus().unwrap();
        let pci = pci::Controller::new(bus, pci::Config::new(0, 3, windows)).unwrap();
        let out = s.run(pci.bring_up(&s, &mut topo)).unwrap();
        assert_eq!(out.failed, 0);
        assert_eq!(topo.len(), 2);
        let f = topo.find(ID).unwrap();
        assert_eq!(f.bdf, Bdf::new(1, 0, 0));
        let dev = pci.device(f);
        dev.enable(true, false).unwrap();
        dev.set_master(true).unwrap();
        assert_eq!(dev.msi_enable(msg, 8), Ok(8));
        assert_eq!(dev.config().read16(4) & 6, 6);
    }
    let ranges = topo.find(ID).unwrap();
    let early = ranges.bar_mem(0).unwrap();
    let high = ranges.bar_mem(2).unwrap();
    assert_eq!(h.memory(early.start, 4096), Some(MEMORY.base));
    assert_eq!(h.memory(high.start, 65536), Some(HIGH.base));
    h.mask_msi(&lease, 0).unwrap();
    s.with_device(|m, _| assert!(m.message(lease.message(7).unwrap())));
    assert!(h.irq_handle().take_irq().unwrap().msi.contains(7));
    {
        let bus = h.bus().unwrap();
        let pci = pci::Controller::new(bus, pci::Config::new(0, 3, windows)).unwrap();
        let dev = pci.device(ranges);
        dev.msi_disable().unwrap();
        dev.set_master(false).unwrap();
    }
    h.release_msi(lease).unwrap();
    check_stop(&s, &mut h);
}
