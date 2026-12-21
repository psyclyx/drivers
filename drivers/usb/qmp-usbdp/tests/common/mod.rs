//! Synthetic PHY worlds.
#![allow(dead_code, unreachable_pub)]
use hw::{Bound, time::us};
use qmp_usbdp::{Config, Controller, Mode, Orientation, Route, Timeouts, Write, regs};
use qmp_usbdp_model::{ModelConfig, QmpModel, resources};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<QmpModel>;
pub type Phy = Controller<'static, SimMmio<QmpModel>>;
pub const ROUTE: Route = Route {
    mode: Mode::UsbDp,
    orientation: Orientation::Reverse,
};
pub const SCRIPT: &[Write] = &[
    Write {
        reg: regs::COM_PLL_IVCO,
        value: 0x1a,
        delay: us(3),
    },
    Write {
        reg: regs::PCS_REFGEN_REQ_CONFIG1,
        value: 0x47,
        delay: us(9),
    },
];

pub fn fast() -> Timeouts {
    Timeouts {
        usb: Bound::new(us(50), us(4)),
        dp_pll: Bound::new(us(800), us(80)),
        dp_ready: Bound::new(us(800), us(80)),
        ..Timeouts::LINUX
    }
}
pub fn config() -> Config<'static> {
    Config {
        timeouts: fast(),
        ..Config::new(SCRIPT)
    }
}
pub fn world() -> (S, Phy) {
    world_with(config(), ModelConfig::default())
}
pub fn world_with(cfg: Config<'static>, model: ModelConfig) -> (S, Phy) {
    let s = Sim::new(QmpModel::new(model), DMA_BASE);
    let phy = Controller::new(s.mmio(), cfg).unwrap();
    (s, phy)
}
pub fn bring_up(s: &S, phy: &mut Phy) {
    s.run(phy.start(s, &mut resources(s), ROUTE)).unwrap();
}
