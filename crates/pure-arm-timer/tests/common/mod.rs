//! Shared scaffolding: a simulated timer frame and a driver attached to it.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_arm_timer::{ArchTimer, Config, MemFrame, Timer};
use pure_arm_timer_model::{ModelConfig, TimerModel};
use pure_sim::{BusAddr, Sim, SimMmio};

pub type S = Sim<TimerModel>;
pub type Frame = MemFrame<SimMmio<TimerModel>>;
pub type Tmr = ArchTimer<Frame>;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// A simulation around a model built from `cfg`, with the virtual timer attached.
pub fn world(cfg: ModelConfig) -> (S, Tmr) {
    world_with(cfg, Config::for_cpu(Timer::Virt, Some(0x411f_d071)))
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Tmr) {
    let sim = Sim::new(TimerModel::new(cfg), BusAddr(0x1000_0000));
    let timer = ArchTimer::new(MemFrame::new(sim.mmio()), config).expect("timer attaches");
    (sim, timer)
}

/// `__arch_timer_setup`'s register side: shut down, EL0 access set.
pub fn bring_up(timer: &Tmr) {
    timer.shutdown();
    timer.set_user_access();
}

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};
