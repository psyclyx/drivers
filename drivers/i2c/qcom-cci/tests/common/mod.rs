//! Synthetic dual-master fixture.
#![allow(dead_code)]

use hw::{Bound, time::us};
use i2c::Addr;
use i2c_model::Eeprom;
use qcom_cci::{Config, Controller, Master, Speed, Timeouts, Timing};
use qcom_cci_model::{CciModel, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};

pub(crate) const ADDR: Addr = Addr::new(0x35);
pub(crate) const HZ: u32 = 37_500_000;
pub(crate) type S = Sim<CciModel>;
pub(crate) type C = Controller<SimMmio<CciModel>>;

pub(crate) fn fast() -> Timeouts {
    let short = Bound::new(us(150), us(5));
    Timeouts {
        reset: short,
        halt: short,
        transfer: short,
    }
}
pub(crate) fn cfg() -> Config {
    let mut c = Config::new(
        HZ,
        [
            Timing::linux(HZ, Speed::Fast),
            Timing::linux(HZ, Speed::Standard),
        ],
    );
    c.timeouts = fast();
    c
}
pub(crate) fn world_with(config: ModelConfig) -> S {
    let mut model = CciModel::new(config);
    model
        .bus_mut(Master::M0)
        .attach(ADDR, Eeprom::from_fn(|byte| byte));
    model
        .bus_mut(Master::M1)
        .attach(ADDR, Eeprom::new([255; 256]));
    S::new(model, DMA_BASE)
}
pub(crate) fn world() -> S {
    world_with(ModelConfig::default())
}
pub(crate) fn bring_up(sim: &S) -> C {
    let mut c = Controller::new(sim.mmio(), cfg()).unwrap();
    sim.run(c.start(sim)).unwrap();
    c
}
