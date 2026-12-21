#![allow(dead_code)]
use cp_pmic::{Config, Controller, Step};
use cp_pmic_model::{Model, ModelConfig};
use hw::time::us;
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::TargetBus;
pub(crate) const SID: u8 = 9;
pub(crate) const OTP: u16 = 0x4ae;
pub(crate) const STEPS: [Step; 2] = [
    Step {
        register: 0x678,
        value: 0x68,
        delay: us(140),
    },
    Step {
        register: 0x67a,
        value: 0xf7,
        delay: us(220),
    },
];
pub(crate) const PEER: ModelConfig = ModelConfig {
    otp: OTP,
    version: 0x86,
};
pub(crate) fn config() -> Config<'static> {
    Config::new(SID, OTP, &STEPS)
}
pub(crate) fn world() -> (Sim<FlatRegs>, Controller<'static>, TargetBus) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let c = Controller::new(config()).unwrap();
    let mut b = TargetBus::default();
    Model::attach(&mut b, SID, PEER).unwrap();
    (s, c, b)
}
pub(crate) fn page(bus: &mut TargetBus, num: u8) -> &mut Model {
    bus.target(Peripheral::new(SID, num).unwrap()).unwrap()
}
