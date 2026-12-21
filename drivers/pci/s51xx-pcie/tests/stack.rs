//! Host bridge, PCI enumeration, endpoint and CPIF ownership.
mod common;
use common::{Link, World, check, world_with};
use cpif::{Command, Interrupt, Mode};
use exynos_cpif::{Event, Signal, Source as Mailbox};
use exynos_cpif_model::fixture::{self, MSI};
use exynos_pcie::{Aperture, Config, Controller, IrqHandle, Msi, MsiRange, Port, Profile, Region};
use exynos_pcie_model::{PortModel, resources, windows};
use hw::{Mmio, PciConfig, PciKey, time::us};
use pci::{
    Topology,
    assign::HostWindows,
    wire::{Range, bar::BarKind, pm::PowerState},
};
use pci_model::Spec;
use s51xx_pcie::{DState, Doorbell, Restore, Source};
use s51xx_pcie_model::ModelConfig;
use sim::Sim;

fn handshake<M: Mmio>(
    rc: &Sim<PortModel>,
    irq: &IrqHandle<M>,
    lease: &MsiRange,
    s: &World,
    d: &mut Link,
    c: &impl PciConfig,
) {
    let (peer, mut data) = fixture::standard();
    data.prepare(&peer, Mode::Boot, 0).unwrap();
    data.start(&peer).unwrap();
    peer.with_device(|m, cx| m.send(cx, Interrupt::Command(Command::InitStart)))
        .unwrap();
    for (expected, reply) in [
        (Event::Init, Command::InitDone),
        (Event::Phone(data.config().caps), Command::InitEnd),
    ] {
        assert!(peer.irq_asserted());
        let msg = s.with_device(|m, _| m.message(0)).unwrap();
        assert_eq!(lease.message(0), Some(msg));
        rc.with_device(|m, _| assert!(m.message(msg)));
        let event = irq.take_irq().unwrap();
        assert!(!event.fault());
        assert_eq!(event.msi.vectors().collect::<Vec<_>>(), [lease.first()]);
        let vector = d.irq_handle().unwrap().take_irq(msg).unwrap();
        assert_eq!(d.on_irq(vector), Ok(Source::Message));
        let sample = data.take_irq(&peer, Mailbox::Message).unwrap();
        peer.with_device(|m, _| m.ack(Mailbox::Message));
        assert_eq!(data.on_irq(&peer, sample), Ok(expected));
        if expected == Event::Init {
            data.ack_init(&peer).unwrap();
        } else {
            data.activate(&peer).unwrap();
            data.announce(&peer).unwrap();
        }
        let ticket = data.publish(&peer).unwrap().unwrap();
        assert_eq!(ticket.signal(), Signal::Message);
        d.ring(s, c, 13).unwrap();
        assert_eq!(
            s.with_device(|m, _| m.delivered().last().copied()),
            Some(13)
        );
        assert_eq!(
            peer.with_device(|m, cx| m.bell(cx, ticket.signal()))
                .unwrap(),
            Some(Interrupt::Command(reply))
        );
        data.notified(&peer, ticket).unwrap();
    }
    peer.run(data.wait_online(&peer)).unwrap();
    assert_eq!(data.state(), exynos_cpif::State::Online);
}
#[test]
fn assign_route_exchange_and_replay() {
    let mem = Region {
        base: 0x4_8000_0000,
        target: 0xd000_0000,
        size: 0x80_0000,
    };
    let mut cfg = Config::new(
        Port::Dual,
        Aperture {
            base: 0x4_4000_0000,
            size: 0x10000,
        },
        core::slice::from_ref(&mem),
        us(25),
    );
    cfg.profile = Profile::Modem;
    cfg.msi = Some(Msi {
        address: MSI,
        banks: 4,
        separate: false,
        address64: true,
    });
    let rc = Sim::new(
        PortModel::new(exynos_pcie_model::ModelConfig {
            port: Port::Dual,
            ..Default::default()
        }),
        sim::DMA_BASE,
    );
    let mut port = Controller::new(windows(rc.mmio()), cfg).unwrap();
    let key = ModelConfig::default().key;
    let spec = Spec::endpoint(key.id, key.class)
        .bar(0, BarKind::Mem64 { prefetch: false }, 65536)
        .msi(2, true)
        .pm(3);
    rc.with_device(|m, _| m.attach(spec));
    rc.run(port.start(&rc, &mut resources(&rc))).unwrap();
    let lease = port.allocate_msi(0, 4).unwrap();
    let pp = port.allocate_msi(2, 1).unwrap();
    port.mask_msi(&lease, 0).unwrap();
    port.mask_msi(&pp, 0).unwrap();
    let host = HostWindows {
        io: None,
        mem: Some(Range::new(mem.target, mem.target + mem.size - 1)),
        pref: None,
        pref_is_64: false,
    };
    let mut topo = Topology::<4>::new();
    let p = pci::Config::new(0, 1, host);
    {
        let bus = pci::Controller::new(port.bus().unwrap(), p).unwrap();
        assert_eq!(rc.run(bus.bring_up(&rc, &mut topo)).unwrap().failed, 0);
    }
    let found = topo.find(key.id).unwrap();
    let bar = found.bar_mem(0).unwrap();
    let doorbell = Doorbell::assigned(bar.start, bar.size()).unwrap();
    assert_eq!(
        doorbell.physical(mem.base),
        port.memory(bar.start, bar.size())
    );
    let irq = port.irq_handle();
    {
        let bus = pci::Controller::new(port.bus().unwrap(), p).unwrap();
        let dev = bus.device(found);
        dev.enable(true, false).unwrap();
        dev.msi_enable(lease.message(0).unwrap(), 4).unwrap();
        dev.set_master(true).unwrap();
        let c = dev.config();
        let (s, mut d, _) = world_with(ModelConfig {
            key: PciKey::read_from(c),
            doorbell,
            ..ModelConfig::default()
        });
        s.with_device(|m, _| m.mirror(c));
        s.run(d.start(&s, c)).unwrap();
        handshake(&rc, &irq, &lease, &s, &mut d, c);
        let mut set = async |target| {
            dev.pme_enable(false).unwrap();
            let target = match target {
                DState::D3Hot => PowerState::D3hot,
                DState::D0 => PowerState::D0,
            };
            dev.set_power_state(&rc, target).await.unwrap();
            Ok(())
        };
        rc.run(d.suspend(&rc, c, &mut set)).unwrap();
        assert_eq!(dev.power_state(), Ok(PowerState::D3hot));
        rc.run(d.resume(&rc, c, Restore::Runtime, &mut set))
            .unwrap();
        s.with_device(|m, _| m.mirror(c));
        assert_eq!(dev.power_state(), Ok(PowerState::D0));
        d.ring(&s, c, 17).unwrap();
        let status = lease.message(1).unwrap();
        let packet = pp.message(0).unwrap();
        rc.with_device(|m, _| {
            assert!(m.message(status));
            assert!(m.message(packet));
        });
        assert_eq!(
            irq.take_irq().unwrap().msi.vectors().collect::<Vec<_>>(),
            [1, 64]
        );
        assert!(d.irq_handle().unwrap().take_irq(packet).is_none());
        assert_eq!(
            d.irq_handle().unwrap().take_irq(status).unwrap().source(),
            Source::Status
        );
        d.stop(&s, c).unwrap();
        dev.msi_disable().unwrap();
        check(&s, &[13, 13, 17]);
    }
    port.release_msi(pp).unwrap();
    port.release_msi(lease).unwrap();
    rc.run(port.stop(&rc, &mut resources(&rc))).unwrap();
    rc.with_device(|m, _| assert_eq!(m.violations(), 0));
}
