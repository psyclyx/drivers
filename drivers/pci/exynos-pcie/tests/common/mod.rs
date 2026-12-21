//! Synthetic non-identity windows and a programmable link partner.
#![allow(dead_code, unreachable_pub)]
use exynos_pcie::{Aperture, Config, Controller, Msi, Port, Region, Timeouts};
use exynos_pcie_model::{ModelConfig, PortModel, resources, windows};
use hw::{Bound, BusAddr, PciId, Window, time::us};
use pci::wire::{bar::BarKind, pcie::PortType};
use pci_model::Spec;
use sim::{DMA_BASE, Sim, SimMmio};
pub type S = Sim<PortModel>;
pub type Host = Controller<'static, Window<SimMmio<PortModel>>>;
pub const VIEW: Aperture = Aperture {
    base: 0x1_2345_0000,
    size: 65536,
};
pub const MEMORY: Region = Region {
    base: 0x3_9000_0000,
    target: 0xa000_0000,
    size: 0x80_0000,
};
pub const HIGH: Region = Region {
    base: 0x4_9100_0000,
    target: 0x10_0000_0000,
    size: 0x40_0000,
};
pub const INBOUND: Region = Region {
    base: 0xfff0_0000,
    target: 0x9_0000_0000,
    size: 0x20_0000,
};
pub const MSI: Msi = Msi {
    address: BusAddr(0x8100_1000),
    banks: 5,
    separate: false,
    address64: false,
};
pub const ID: PciId = PciId::new(0x1234, 0xabcd);
pub fn endpoint() -> Spec {
    Spec::endpoint(ID, 0x02_8000)
        .bar(0, BarKind::Mem32 { prefetch: false }, 0x1000)
        .bar(2, BarKind::Mem64 { prefetch: true }, 0x1_0000)
        .pcie(PortType::Endpoint, 0, 0x14_0c23, None)
        .msi(3, true)
        .pm(0)
        .l1ss(0x11_0a1f)
        .vendor_reg(0x70c, 0x101, 0x3800_0000)
}
pub fn radio() -> Spec {
    Spec::endpoint(ID, 0x02_8000)
        .vendor_reg(0xb8, 0x14_0c13, 0)
        .vendor_reg(0xbc, 0x2000_0000, 0xffff)
        .vendor_reg(0xd4, 2, 0xffff)
        .vendor_reg(0x1b4, 0, u32::MAX)
        .vendor_reg(0x244, 0x11_0a1f, 0)
        .vendor_reg(0x248, 0, u32::MAX)
        .vendor_reg(0x24c, 0, u32::MAX)
}
pub fn fast() -> Timeouts {
    let bound = Bound::new(us(140), us(10));
    Timeouts {
        lock: bound,
        power_down: bound,
        link: bound,
        atu: bound,
        change: bound,
        exit: bound,
        turn_off: bound,
        settle: us(20),
        ..Timeouts::LINUX
    }
}
pub fn config() -> Config<'static> {
    Config {
        timeouts: fast(),
        retries: exynos_pcie::Retries { attempts: 3 },
        last: 3,
        outbound_count: 5,
        inbound_count: 2,
        inbound: &[INBOUND],
        msi: Some(MSI),
        ..Config::new(Port::Single, VIEW, &[MEMORY, HIGH], us(25))
    }
}
pub fn dual() -> Config<'static> {
    Config {
        port: Port::Dual,
        width: 2,
        msi: Some(Msi {
            separate: true,
            ..MSI
        }),
        ..config()
    }
}
pub fn world_with(cfg: &Config<'static>, mut model: ModelConfig) -> (S, Host) {
    model.port = cfg.port;
    model.secondary = cfg.primary + 1;
    model.separate = cfg.msi.is_some_and(|m| m.separate);
    let s = Sim::new(PortModel::new(model), DMA_BASE);
    let h = Controller::new(windows(s.mmio()), *cfg).unwrap();
    (s, h)
}
pub fn world() -> (S, Host) {
    world_with(&config(), ModelConfig::default())
}
pub fn bring_up(s: &S, h: &mut Host) {
    s.run(h.start(s, &mut resources(s))).unwrap();
}
pub fn check_stop(s: &S, h: &mut Host) {
    s.run(h.stop(s, &mut resources(s))).unwrap();
    idle(s);
}
pub fn idle(s: &S) {
    s.with_device(|m, _| {
        assert_eq!(m.votes(), 0);
        assert_eq!(m.violations(), 0);
    });
}
