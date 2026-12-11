//! Shared scaffolding for the scenario tests: a simulated 8254 and the
//! attach / counting-check steps.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_pit::ctrl::{Config, Controller, Timeouts};
use pure_pit::wire::Channel;
use pure_pit_model::{ModelConfig, PitModel};
use pure_sim::{BusAddr, Sim, SimMmio};

pub type S = Sim<PitModel>;
pub type Dev = Controller<SimMmio<PitModel>>;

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

/// A simulation with a model built from `cfg` and the driver attached
/// with the PC defaults.
pub fn world(cfg: ModelConfig) -> (S, Dev) {
    world_with(cfg, &Config::pc())
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Dev) {
    let sim = Sim::new(PitModel::new(cfg), BusAddr(0x1000_0000));
    let pit = Controller::new(sim.mmio(), *config);
    (sim, pit)
}

/// The chip counts: returns the first latched count of channel 0.
pub fn bring_up(sim: &S, pit: &Dev) -> u16 {
    sim.run(pit.verify_counting(sim, Channel::Ch0))
        .expect("verify_counting")
}

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};
