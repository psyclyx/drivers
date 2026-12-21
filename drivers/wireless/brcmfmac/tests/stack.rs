//! BAR and MSI setup over a live root-port and PCI-core model.
mod common;
#[path = "stack/pages.rs"]
mod pages;
use brcmfmac::{Device, Flow, Signals, Slot, Timing, Wake, regs::config as cfg, signals::HostMode};
use brcmfmac_model::{Function, ModelConfig};
use common::*;
use exynos_pcie::{Aperture, Config, Controller, Msi, MsiRange, Port, Region, Suspend};
use exynos_pcie_model::{PortModel, resources, windows};
use exynos_pinctrl::{Controller as Bank, Group, Pin};
use exynos_pinctrl_model::PinModel;
use gpio::Line;
use hw::{BusAddr, PciConfig, PciKey, Window, time::us};
use pages::Pages;
use pci::{
    Topology,
    assign::HostWindows,
    wire::{Range, bar::BarKind, pm::PowerState},
};
use pci_model::Spec;
use sim::{Sim, SimMmio};

// Forward PCI configuration through the host. Mirror the result of
// successful writes into the independently modelled BAR decoder.
struct Wired<'a, C>(&'a C, &'a Function);
impl<C: PciConfig> PciConfig for Wired<'_, C> {
    fn read32(&self, offset: u16) -> u32 {
        self.0.read32(offset)
    }
    fn write32(&self, offset: u16, value: u32) {
        self.0.write32(offset, value);
        self.1.write32(offset, self.0.read32(offset));
    }
}

struct WakeBank {
    sim: Sim<PinModel>,
    io: Bank<SimMmio<PinModel>>,
    wires: Signals<Pin>,
}
impl WakeBank {
    fn new() -> Self {
        let group = Group::Alive;
        let sim = Sim::new(PinModel::new(group), sim::DMA_BASE);
        let mut io = Bank::new(sim.mmio(), group);
        let line = |n| Line {
            pin: group.pin(0, n).unwrap(),
            active_low: false,
        };
        let wires = Signals {
            enable: line(0),
            device: None,
            host: Some(line(1)),
            timing: Timing::LINUX,
        };
        wires.claim(&mut io).unwrap();
        sim.run(wires.power_on(&sim, &mut io)).unwrap();
        Self { sim, io, wires }
    }
    fn arm(&mut self) {
        assert!(!self.wires.arm_host(&mut self.io, HostMode::Edge).unwrap());
    }
    fn pulse(&mut self) {
        let irq = self.io.irq_handle();
        let pin = self.wires.host.unwrap().pin;
        self.sim.with_device(|m, _| {
            m.input(pin, true);
            m.input(pin, false);
        });
        assert!(self.sim.irq_asserted());
        assert!(irq.take_irq(pin).unwrap());
        assert!(!irq.level(pin).unwrap());
        self.wires.mask_host(&mut self.io).unwrap();
    }
}

struct Link<'a> {
    rc: &'a Sim<PortModel>,
    lease: &'a MsiRange,
    found: &'a pci::Function,
    cfg: pci::Config,
    endpoint: &'a Function,
}

impl Link<'_> {
    fn cycle(
        &self,
        port: &mut Controller<'_, Window<SimMmio<PortModel>>>,
        s: &S,
        radio: &mut pages::Radio<'_>,
        pages: &mut Pages<'_>,
        mode: Suspend,
        wake: &mut WakeBank,
    ) {
        s.run(radio.suspend(s, |_| {})).unwrap();
        port.mask_msi(self.lease, 1).unwrap();
        wake.arm();
        {
            let pci = pci::Controller::new(port.bus().unwrap(), self.cfg).unwrap();
            let dev = pci.device(self.found);
            radio.save_pci(&Wired(dev.config(), self.endpoint)).unwrap();
            self.rc
                .run(dev.set_power_state(self.rc, PowerState::D3hot))
                .unwrap();
            assert_eq!(dev.power_state(), Ok(PowerState::D3hot));
        }
        pages.suspend(s);
        self.rc
            .run(port.suspend(self.rc, &mut resources(self.rc), mode))
            .unwrap();
        wake.pulse();
        self.rc
            .run(port.resume(self.rc, &mut resources(self.rc)))
            .unwrap();
        {
            let pci = pci::Controller::new(port.bus().unwrap(), self.cfg).unwrap();
            let dev = pci.device(self.found);
            self.rc
                .run(dev.set_power_state(self.rc, PowerState::D0))
                .unwrap();
            radio
                .restore_pci(&Wired(dev.config(), self.endpoint))
                .unwrap();
            assert_eq!(dev.power_state(), Ok(PowerState::D0));
            assert_ne!(dev.config().read16(4) & 4, 0);
        }
        pages.resume(s, self.rc);
        s.run(radio.resume(s)).unwrap();
        port.mask_msi(self.lease, 0).unwrap();
        self.rc
            .with_device(|m, _| assert!(m.message(self.lease.message(0).unwrap())));
        let captured = port.irq_handle().capture().unwrap();
        let events = port
            .on_capture(self.rc, captured, &[self.lease])
            .unwrap()
            .unwrap();
        assert!(events.msi.contains(0));
    }
}

#[test]
fn train_size_route_and_boot() {
    exercise(false);
}

#[test]
fn aggregate_traffic_across_both_power_modes() {
    exercise(true);
}
fn exercise(aggregate: bool) {
    let mut wake = WakeBank::new();
    let (s, mut c, endpoint) = world();
    let model = ModelConfig::default();
    let view = Aperture {
        base: 0x4_1000_0000,
        size: 0x10000,
    };
    let mem = Region {
        base: 0x4_2000_0000,
        target: 0xb000_0000,
        size: 0x80_0000,
    };
    let inbound = Region {
        base: 0x1_0000_0000,
        target: 0x9_0000_0000,
        size: 0x20_0000,
    };
    let outbound = [mem];
    let mut cfg = Config::new(Port::Single, view, &outbound, us(25));
    let dma = [inbound];
    cfg.inbound = &dma;
    cfg.inbound_count = 1;
    cfg.msi = Some(Msi {
        address: BusAddr(0x8800_1000),
        banks: 1,
        separate: false,
        address64: false,
    });
    let rc = Sim::new(
        PortModel::new(exynos_pcie_model::ModelConfig::default()),
        sim::DMA_BASE,
    );
    let mut port = Controller::new(windows(rc.mmio()), cfg).unwrap();
    let mut spec = Spec::endpoint(model.id, 0x02_8000)
        .bar(0, BarKind::Mem64 { prefetch: false }, 0x8000)
        .bar(
            2,
            BarKind::Mem64 { prefetch: false },
            u64::from(model.tcm_bytes),
        )
        .pm(0x0803)
        .msi(0, true);
    for offset in [
        cfg::BAR0_WIN,
        cfg::BAR0_WIN2,
        cfg::BAR1_WIN,
        cfg::SUBSYSTEM_CONTROL,
        cfg::INDBP_ADDR,
        cfg::INDBP_DATA,
    ] {
        spec = spec.vendor_reg(offset, endpoint.read32(offset), u32::MAX);
    }
    rc.with_device(|m, _| m.attach(spec));
    rc.run(port.start(&rc, &mut resources(&rc))).unwrap();
    let lease = port.allocate_msi(0, 1).unwrap();
    let msg = lease.message(0).unwrap();
    port.mask_msi(&lease, 0).unwrap();
    let host = HostWindows {
        io: None,
        mem: Some(Range::new(mem.target, mem.target + mem.size - 1)),
        pref: None,
        pref_is_64: false,
    };
    let mut topo = Topology::<4>::new();
    let pci_cfg = pci::Config::new(0, 1, host);
    {
        let pci = pci::Controller::new(port.bus().unwrap(), pci_cfg).unwrap();
        assert_eq!(rc.run(pci.bring_up(&rc, &mut topo)).unwrap().failed, 0);
    }
    let found = topo.find(model.id).unwrap();
    for (bar, expected) in [(0, 0x8000), (2, u64::from(model.tcm_bytes))] {
        let range = found.bar_mem(bar).unwrap();
        assert_eq!(range.size(), expected);
        assert!(port.memory(range.start, range.size()).is_some());
    }
    {
        let pci = pci::Controller::new(port.bus().unwrap(), pci_cfg).unwrap();
        let device = pci.device(found);
        device.enable(true, false).unwrap();
        device.msi_enable(msg, 1).unwrap();
        let p = Wired(device.config(), &endpoint);
        assert_eq!(PciKey::read_from(&p).id, c.config().key.id);
        s.run(c.prepare(&s, &p)).unwrap();
        s.run(c.boot(&s, &p, &image())).unwrap();
    }
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 5];
    let mm = Sim::new(sysmmu_v9_model::Model::default(), sim::DMA_BASE);
    let block = sysmmu_v9::Block::new(mm.alloc(sysmmu_v9::wire::ROOT, 4096)).unwrap();
    let (mut pages, rings) = Pages::new(&s, &rc, &mm, &block);
    let mut radio = Device::new(c, rings, &mut flows, &mut slots);
    if aggregate {
        s.with_device(|m, _| m.offer_aggregation(0x0e, 10, 7));
        let offer = radio.controller().aggregate_offer().unwrap();
        radio
            .start_aggregated(
                &s,
                DEPTHS,
                Wake::InBand,
                brcmfmac::TxTags::NONE,
                offer.modes(),
            )
            .unwrap();
    } else {
        radio.start(&s, DEPTHS, Wake::InBand).unwrap();
    }
    radio.create(&s, KEY).unwrap();
    assert!(s.irq_asserted());
    rc.with_device(|m, _| assert!(m.message(msg)));
    let captured = port.irq_handle().capture().unwrap();
    let events = port.on_capture(&rc, captured, &[&lease]).unwrap().unwrap();
    assert!(events.msi.contains(0));
    radio.on_irq(radio.controller().irq_handle().take_irq().unwrap());
    assert_ne!(radio.take_pending().0, 0);
    radio.poll(&s, brcmfmac::Ring::Control).unwrap();
    pages.traffic(&s, &mut radio);
    let link = Link {
        rc: &rc,
        lease: &lease,
        found,
        cfg: pci_cfg,
        endpoint: &endpoint,
    };
    for mode in [Suspend::Retain, Suspend::PowerOff] {
        link.cycle(&mut port, &s, &mut radio, &mut pages, mode, &mut wake);
        pages.traffic(&s, &mut radio);
    }
    {
        let pci = pci::Controller::new(port.bus().unwrap(), pci_cfg).unwrap();
        let device = pci.device(found);
        s.run(radio.stop(&s, &Wired(device.config(), &endpoint)))
            .unwrap();
        device.msi_disable().unwrap();
    }
    pages.stop(&s);
    port.release_msi(lease).unwrap();
    rc.run(port.stop(&rc, &mut resources(&rc))).unwrap();
    rc.with_device(|m, _| assert_eq!(m.violations(), 0));
    wake.sim
        .run(wake.wires.power_off(&wake.sim, &mut wake.io))
        .unwrap();
}
