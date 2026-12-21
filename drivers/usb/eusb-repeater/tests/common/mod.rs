//! Synthetic eUSB settings and bus.
#![allow(dead_code, unreachable_pub)]
use eusb_repeater::{Config, Controller, Timeouts, Tune, regs};
use eusb_repeater_model::{ModelConfig, Repeater};
use i2c::Addr;
use i2c_model::SimI2c;
use sim::{DMA_BASE, FlatRegs, Sim};
pub type S = Sim<FlatRegs>;
pub type C = Controller<'static>;
pub const ADDRESS: Addr = Addr::new(0x31);
pub const TUNES: &[Tune] = &[
    Tune::byte(regs::UART_PORT1, 0x23),
    Tune {
        reg: regs::U_TX_ADJUST_PORT1,
        shift: 3,
        mask: 7,
        value: 3,
    },
    Tune {
        reg: regs::U_TX_ADJUST_PORT1,
        shift: 0,
        mask: 3,
        value: 2,
    },
    Tune::byte(regs::E_HS_TX_PRE_EMPHASIS_P1, 0x35),
];
pub fn fast() -> Timeouts {
    Timeouts::LINUX
}
pub fn config() -> Config<'static> {
    Config {
        timeouts: fast(),
        ..Config::new(ADDRESS, TUNES)
    }
}
pub fn world() -> (S, SimI2c, C) {
    world_with(config(), ModelConfig::default())
}
pub fn world_with(cfg: Config<'static>, model: ModelConfig) -> (S, SimI2c, C) {
    let b = SimI2c::new(Repeater::new(model).bus(ADDRESS));
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        b,
        Controller::new(cfg).unwrap(),
    )
}
pub fn device(b: &mut SimI2c) -> &mut Repeater {
    b.bus.target_mut::<Repeater>(ADDRESS).unwrap()
}
pub fn power(h: &S, b: &mut SimI2c, c: &mut C, on: bool, data: bool) {
    device(b).supply(h.now(), on);
    h.run(c.supply(b, h, on, data)).unwrap();
}
pub fn bring_up(h: &S, b: &mut SimI2c, c: &mut C) {
    power(h, b, c, true, true);
    h.run(c.start(b, h)).unwrap();
}
