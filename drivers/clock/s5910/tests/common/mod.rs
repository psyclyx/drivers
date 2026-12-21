#![allow(dead_code)]
use hw::time::us;
use s5910::{Config, Controller, Step, regs::DCXO_LPM};
use s5910_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::TargetBus;
pub(crate) const SID: u8 = 12;
pub(crate) const ON: [Step; 2] = [
    Step {
        delay: us(40),
        register: 0x191,
        value: 0xaa,
    },
    Step {
        delay: us(75),
        register: DCXO_LPM,
        value: 0x12,
    },
];
pub(crate) const OFF: [Step; 1] = [Step {
    delay: us(50),
    register: DCXO_LPM,
    value: 0x2a,
}];
pub(crate) fn config() -> Config<'static> {
    Config::new(SID, &ON, &OFF)
}
pub(crate) fn world() -> (Sim<FlatRegs>, Controller<'static>, TargetBus) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let c = Controller::new(config()).unwrap();
    let mut b = TargetBus::default();
    Model::attach(
        &mut b,
        SID,
        ModelConfig {
            mode: 0x2a,
            identification: 0x76,
        },
    )
    .unwrap();
    (s, c, b)
}
pub(crate) fn page(bus: &mut TargetBus, num: u8) -> &mut Model {
    bus.target(Peripheral::new(SID, num).unwrap()).unwrap()
}
