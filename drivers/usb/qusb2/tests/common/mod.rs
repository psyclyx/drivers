//! Shared QUSB2 v2 worlds and synthetic tuning.
#![allow(dead_code, unreachable_pub)]
use hw::{Bound, time::us};
use qusb2::{Config, Controller, Inputs, Role, Timeouts, Write, regs::*};
use qusb2_model::{ModelConfig, Qusb2Model, resources};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<Qusb2Model>;
pub type Phy = Controller<'static, SimMmio<Qusb2Model>>;
pub const DEVICE_INIT: &[Write] = &[Write::new(PORT_TUNE1, 0xad), Write::new(BIAS_CTRL_2, 0x31)];
pub const HOST_INIT: &[Write] = &[
    Write::new(PWR_CTRL1, 1),
    Write::new(PORT_TUNE1, 0x0e),
    Write::new(PWR_CTRL1, 2),
];

pub fn fast() -> Timeouts {
    Timeouts {
        ready: Bound::new(us(20), us(2)),
        ..Timeouts::LINUX
    }
}
pub fn config() -> Config<'static> {
    Config {
        host_init: Some(HOST_INIT),
        override_bias: true,
        timeouts: fast(),
        ..Config::new(DEVICE_INIT)
    }
}
pub fn world() -> (S, Phy) {
    world_with(config(), ModelConfig::default())
}
pub fn world_with(cfg: Config<'static>, model: ModelConfig) -> (S, Phy) {
    let sim = Sim::new(Qusb2Model::new(model), DMA_BASE);
    let phy = Controller::new(sim.mmio(), cfg).unwrap();
    (sim, phy)
}
pub fn bring_up(s: &S, phy: &mut Phy) {
    s.run(phy.start(s, &mut resources(s), Role::Device, Inputs::default()))
        .unwrap();
}
