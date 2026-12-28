//! Start, its failures, and configuration space.
mod common;
use common::*;
use hw::{Mmio, PciConfig, PciId, time::ms};
use pci::{Bdf, ConfigSpace, regs as c};
use qcom_pcie::{
    Bus, Config, Error, Fault, Invalid, LinkSpeed, Performance, Request, Reset, Resource,
    Sequencer, State, StreamEntry, Unsupported, Wait,
    regs::{atu, dbi, parf},
};
use qcom_pcie_model::{ATU, ECAM, Fault as Inject, ModelConfig, PARF, PortModel, resources};

type B<'a> = Bus<'a, hw::Window<sim::SimMmio<PortModel>>>;

#[test]
fn start_programs_the_port_and_reaches_the_endpoint() {
    let (s, mut host) = running(&config(), ModelConfig::default());
    let link = host.status().unwrap();
    assert_eq!((link.speed, link.width), (Some(LinkSpeed::Gt8), 2));
    let bus = host.bus().unwrap();
    assert_eq!(PciId::read_from(&bus.function(B::ENDPOINT)), ID);
    let root = bus.function(B::ROOT);
    assert_eq!(PciId::read_class_from(&root), 0x06_0400);
    assert_eq!(root.read8(c::PCI_INTERRUPT_LINE + 1), 1);
    assert!(root.find_capability(c::PCI_CAP_ID_MSIX).is_none());
    assert!(root.find_capability(c::PCI_CAP_ID_EXP).is_some());
    s.with_device(|m, _| {
        for (i, &w) in PROGRAM.iter().enumerate() {
            assert_eq!(m.program(i * 4), w);
        }
        assert_eq!((m.program(0x1000), m.program(0x1004)), (4, 0x1c));
        assert_eq!(m.program(0x1090), 1);
        let writes: Vec<_> = PHY.chunks(3).map(|w| (w[0] as usize, w[1])).collect();
        assert_eq!(m.phy_writes()[0], (0x440, 3));
        assert_eq!(m.phy_writes()[1..], writes);
        assert_eq!((m.stream(0), m.stream(0x100)), (Some(0), Some(1)));
        assert_eq!(m.stream(0x200), None);
        // Two lanes: one word at Gen3, one at Gen4.
        for at in [0x154, 0x188] {
            assert_eq!(m.peek(ECAM, at), 0x5555_5555);
            assert_eq!(m.peek(ECAM, at + 4), 0);
        }
        assert_eq!(m.peek(ECAM, dbi::MISC.offset) & 1, 0);
        assert_eq!(m.peek(ECAM, dbi::AUX_FREQ.offset), 20);
        assert_eq!(m.peek(ECAM, 0x78) & 0x700f, 0x500f);
        assert_eq!(m.peek(PARF, parf::SPACE_HIGH.offset), 1 << 31);
        assert_eq!(m.peek(PARF, parf::BLOCK_READ.offset), 0x1000);
        assert_eq!(m.peek(PARF, parf::BLOCK_READ_LIMIT.offset), 0xf_ffff);
        assert_eq!(m.peek(PARF, parf::ECAM_HIGH.offset), 4);
        assert_eq!(m.peek(PARF, 0), 0x365e | 1 << 26);
        assert_eq!(m.peek(PARF, parf::CONFIG3.offset), 0);
        assert_eq!(m.peek(PARF, parf::MANAGER.offset), 9);
        assert_eq!(m.peek(PARF, parf::REQUESTER_HALT.offset), 0);
        assert_eq!(m.peek(ATU, atu::LIMIT.offset), 0x1f_ffff);
        assert_eq!(m.peek(ATU, atu::STRIDE + atu::LIMIT.offset), 0x3f_ffff);
        assert_eq!(m.level(), Performance::Link(LinkSpeed::Gt8));
    });
    bounded(&s, host.stop(&s, &mut resources(&s))).unwrap();
    s.with_device(|m, _| assert!(m.idle()));
    clean(&s);
}
#[test]
fn requests_follow_the_vendor_order() {
    use Request as Q;
    let (s, mut host) = running(&config(), ModelConfig::default());
    bounded(&s, host.stop(&s, &mut resources(&s))).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.requests(),
            [
                Q::Hold(Resource::Pins, true),
                Q::Hold(Resource::Domain, true),
                Q::Performance(Performance::Link(LinkSpeed::Gt8)),
                Q::Reset(Reset::Endpoint, true),
                Q::Reset(Reset::Core, true),
                Q::Reset(Reset::Phy, true),
                Q::Reset(Reset::Phy, false),
                Q::Reset(Reset::Core, false),
                Q::Reset(Reset::Endpoint, false),
                Q::Reset(Reset::Endpoint, true),
                Q::Reset(Reset::Core, true),
                Q::Reset(Reset::Phy, true),
                Q::Reset(Reset::Phy, false),
                Q::Reset(Reset::Core, false),
                Q::Performance(Performance::Off),
                Q::Hold(Resource::Domain, false),
                Q::Hold(Resource::Pins, false),
            ]
        );
    });
}
#[test]
fn a_slower_partner_lowers_the_level() {
    let model = ModelConfig {
        partner: LinkSpeed::Gt5,
        ..ModelConfig::default()
    };
    let (s, host) = running(&config(), model);
    assert_eq!(host.status().unwrap().speed, Some(LinkSpeed::Gt5));
    let level = Performance::Link(LinkSpeed::Gt5);
    assert_eq!(host.performance(), Some(level));
    assert_eq!(level.levels(), [3, 3]);
    s.with_device(|m, _| {
        assert_eq!(m.level(), level);
        assert_eq!(m.peek(ECAM, 0xa0) & 15, 2);
    });
    clean(&s);
}
#[test]
fn an_older_wrapper_gets_its_width_bit() {
    let model = ModelConfig {
        version: 0x13bf,
        ..ModelConfig::default()
    };
    let (s, _host) = running(&config(), model);
    s.with_device(|m, _| assert_eq!(m.peek(PARF, parf::CONFIG3.offset), 1 << 8));
    clean(&s);
}
#[test]
fn failures_leave_the_port_off_and_restartable() {
    for (fault, wait) in [(Inject::Phy, Wait::Phy), (Inject::Training, Wait::Link)] {
        let (s, mut host) = world(&short(), ModelConfig::default());
        s.with_device(|m, _| m.inject(fault));
        let result = start(&s, &mut host);
        assert!(matches!(result, Err(Error::Timeout { waiting_for, .. }) if waiting_for == wait));
        assert_eq!(host.state(), State::Failed);
        s.with_device(|m, _| {
            assert!(m.idle());
            m.clear();
        });
        assert_eq!(start(&s, &mut host), Err(Invalid::State.into()));
        bounded(&s, host.recover(&s, &mut resources(&s))).unwrap();
        assert!(host.status().unwrap().active);
        clean(&s);
    }
}
#[test]
fn a_refused_request_is_reported_and_unwound() {
    let steps = {
        let (s, _) = running(&short(), ModelConfig::default());
        s.with_device(|m, _| m.requests().to_vec())
    };
    for request in steps {
        let (s, mut host) = world(&short(), ModelConfig::default());
        s.with_device(|m, _| m.inject(Inject::Refuse(request)));
        assert_eq!(
            start(&s, &mut host),
            Err(Error::Device(Fault::Resource { request }))
        );
        bounded(&s, host.stop(&s, &mut resources(&s))).unwrap();
        s.with_device(|m, _| assert!(m.idle(), "{request:?}"));
        start(&s, &mut host).unwrap();
        clean(&s);
    }
}
#[test]
fn a_dropped_start_can_always_be_stopped() {
    let mut done = false;
    for step in 0..200 {
        let (s, mut host) = world(&short(), ModelConfig::default());
        let limit = hw::time::us(step * 77 + 1);
        done = s
            .run_within(limit, host.start(&s, &mut resources(&s)))
            .is_some();
        bounded(&s, host.stop(&s, &mut resources(&s))).unwrap();
        s.with_device(|m, _| assert!(m.idle(), "after {limit:?}"));
        start(&s, &mut host).unwrap();
        clean(&s);
        if done {
            break;
        }
    }
    assert!(done);
}
#[test]
fn a_port_slower_than_asked_is_unsupported() {
    let model = ModelConfig {
        port: LinkSpeed::Gt5,
        ..ModelConfig::default()
    };
    let (s, mut host) = world(&config(), model);
    assert_eq!(
        start(&s, &mut host),
        Err(Error::Unsupported(Unsupported::Speed { max: 2 }))
    );
    s.with_device(|m, _| assert!(m.idle()));
    clean(&s);
}
#[test]
fn configuration_space_rejects_what_is_not_there() {
    let (s, mut host) = running(&config(), ModelConfig::default());
    let bus = host.bus().unwrap();
    for (bdf, at) in [
        (Bdf::new(0, 0, 1), 0),
        (Bdf::new(0, 1, 0), 0),
        (Bdf::new(1, 1, 0), 0),
        (Bdf::new(4, 0, 0), 0),
        (B::ENDPOINT, 2),
        (B::ENDPOINT, 4096),
    ] {
        assert_eq!(bus.read32(bdf, at), u32::MAX);
        bus.write32(bdf, at, 0);
    }
    // Native narrow writes.
    bus.write8(B::ENDPOINT, c::PCI_INTERRUPT_LINE, 0x5a);
    assert_eq!(bus.read16(B::ENDPOINT, c::PCI_INTERRUPT_LINE) & 0xff, 0x5a);
    s.with_device(|m, _| m.link_down());
    assert_eq!(bus.read32(B::ENDPOINT, 0), u32::MAX);
    assert_ne!(bus.read32(B::ROOT, 0), u32::MAX);
    clean(&s);
}
#[test]
fn the_pci_core_enumerates_through_the_port() {
    let (s, mut host) = running(&config(), ModelConfig::default());
    let bus = host.bus().unwrap();
    // Buses 1 to 3 behind the port, as the core would assign them.
    bus.write32(B::ROOT, c::PCI_PRIMARY_BUS, 0x0003_0100);
    let found: Vec<_> = (0..32)
        .flat_map(|dev| (0..8).map(move |f| Bdf::new(1, dev, f)))
        .filter(|&b| bus.read16(b, 0) != u16::MAX)
        .collect();
    assert_eq!(found, [B::ENDPOINT]);
    clean(&s);
}
#[test]
fn settings_are_checked_before_any_access() {
    let bad = |change: fn(&mut Config<'static>), want: Invalid| {
        let mut cfg = config();
        change(&mut cfg);
        let s = sim::Sim::new(PortModel::new(ModelConfig::default()), sim::DMA_BASE);
        let result = qcom_pcie::Controller::new(qcom_pcie_model::windows(s.mmio()), cfg);
        assert_eq!(result.err(), Some(want.into()));
        assert_eq!(s.records().len(), 0);
    };
    bad(|x| x.last = 0, Invalid::Ecam);
    bad(|x| x.ecam += 4096, Invalid::Ecam);
    bad(|x| x.atu += 4, Invalid::Ecam);
    bad(|x| x.speed = LinkSpeed::Gt16, Invalid::Link);
    bad(|x| x.scaled = LinkSpeed::Gt32, Invalid::Link);
    bad(|x| x.read_request = 6, Invalid::Link);
    bad(|x| x.aux_mhz = 0, Invalid::Clock);
    bad(|x| x.idle = ms(200_000), Invalid::Clock);
    bad(
        |x| x.timeouts.phy = hw::Bound::new(ms(1), ms(0)),
        Invalid::Link,
    );
    bad(
        |x| {
            x.streams = &[StreamEntry {
                requester: 1,
                sid: 0,
            }; 2];
        },
        Invalid::Streams,
    );
    for words in [&[][..], &[0, 1], &[2, 1, 0], &[0x2000, 1, 0]] {
        assert!(qcom_pcie::PhySequence::new(words).is_err());
    }
    for (first, start) in [
        (4, 0x90),
        (0x1002, 0x1090),
        (0x1000, 0x1004),
        (0x1000, 0x7000),
    ] {
        assert!(Sequencer::new(PROGRAM, BRANCH, first, start).is_err());
    }
    assert!(Sequencer::new(&[], BRANCH, 0x1000, 0x1090).is_err());
}
#[test]
fn a_vanished_port_is_gone_and_needs_no_registers_to_release() {
    let (s, mut host) = running(&config(), ModelConfig::default());
    s.with_device(|m, _| m.vanish());
    assert_eq!(host.status().err(), Some(Error::Gone));
    assert_eq!(s.mmio().read32(0), u32::MAX);
    let mut op = resources(&s);
    assert_eq!(bounded(&s, host.stop(&s, &mut op)), Err(Error::Gone));
    bounded(&s, host.release_removed(&s, &mut op)).unwrap();
    s.with_device(|m, _| assert!(m.idle()));
    clean(&s);
}
