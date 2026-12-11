//! Shared scaffolding for the scenario tests: a simulated HPET block and
//! the attach / enable steps.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_hpet::ctrl::{Config, Controller, Timeouts};
use pure_hpet::timer::Timer;
use pure_hpet_model::{HpetModel, ModelConfig};
use pure_sim::{BusAddr, Sim, SimMmio};

pub type S = Sim<HpetModel>;
pub type Ctrl = Controller<SimMmio<HpetModel>>;
pub type Tmr = Timer<SimMmio<HpetModel>>;

/// QEMU's counter period.
pub const PERIOD_FS: u32 = 10_000_000;
/// QEMU's counter frequency.
pub const FREQ_HZ: u64 = 100_000_000;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// Linux's bounds (they are already short).
pub fn fast() -> Timeouts {
    Timeouts::LINUX
}

/// A simulation with a model built from `cfg` and a controller attached
/// with Linux's x86 defaults.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, &Config::default_x86())
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl) {
    let sim = Sim::new(HpetModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(sim.mmio(), *config).expect("controller attaches");
    (sim, ctrl)
}

/// `hpet_enable()`: validated, sanitised, counting, legacy routing on.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) {
    sim.run(ctrl.enable(sim)).expect("enable");
}

/// Timer `n` over a second handle.
pub fn timer(sim: &S, ctrl: &Ctrl, n: u8) -> Tmr {
    ctrl.timer(n, sim.mmio()).expect("timer")
}

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};
