//! One synthetic endpoint, translated BAR, MSI and link power.
use exynos_pcie::{Aperture, Config, Controller, LinkPower, Msi, Port, Region, Suspend};
use exynos_pcie_model::{ModelConfig, PortModel, resources, windows};
use hw::{BusAddr, PciId, time::us};
use pci::{
    ConfigSpace,
    wire::{bar::BarKind, pcie::PortType},
};
use pci_model::Spec;
use sim::{DMA_BASE, Sim};
fn main() {
    let mut model = PortModel::new(ModelConfig::default());
    let id = PciId::new(0x1234, 0x4567);
    model.attach(
        Spec::endpoint(id, 0x02_8000)
            .bar(0, BarKind::Mem32 { prefetch: false }, 4096)
            .pcie(PortType::Endpoint, 0, 0x0c13, None)
            .l1ss(0x11_0a1f),
    );
    let mem = Region {
        base: 0x2_0000_0000,
        target: 0x1100_0000,
        size: 0x40_0000,
    };
    let s = Sim::new(model, DMA_BASE);
    let view = Aperture {
        base: 0x1_0000_0000,
        size: 4096,
    };
    let regions = [mem];
    let mut config = Config::new(Port::Single, view, &regions, us(50));
    config.msi = Some(Msi {
        address: BusAddr(0x8000_0000),
        banks: 2,
        separate: false,
        address64: false,
    });
    let mut h = Controller::new(windows(s.mmio()), config).unwrap();
    let mut op = resources(&s);
    s.run(h.start(&s, &mut op)).unwrap();
    let endpoint = h.bus().unwrap().endpoint();
    assert_eq!(PciId::read_from(&h.bus().unwrap().function(endpoint)), id);
    let bar = h.assign_bar(endpoint, 0, mem.target).unwrap();
    let range = h.allocate_msi(1, 4).unwrap();
    h.mask_msi(&range, 0).unwrap();
    let msg = range.message(2).unwrap();
    s.with_device(|m, _| assert!(m.message(msg)));
    let irq = h.irq_handle().take_irq().unwrap();
    assert!(irq.msi.contains(34));
    h.release_msi(range).unwrap();
    h.set_link_power(LinkPower::L12).unwrap();
    s.with_device(|m, _| assert!(m.enter_l1()));
    s.run(h.exit_l1(&s)).unwrap();
    s.run(h.suspend(&s, &mut op, Suspend::Retain)).unwrap();
    s.run(h.resume(&s, &mut op)).unwrap();
    let status = h.status().unwrap();
    println!(
        "PCIe {} x{}, BAR0 at {:#x}, vector {}",
        status.speed.unwrap(),
        status.width,
        bar.base,
        msg.data
    );
    s.run(h.stop(&s, &mut op)).unwrap();
    s.with_device(|m, _| assert_eq!((m.votes(), m.violations()), (0, 0)));
}
