//! Shared scaffolding: a simulated timer frame and a driver attached to it.
#![allow(dead_code, unreachable_pub)]

use arm_timer::{ArchTimer, Config, MemFrame, Timer};
use arm_timer_model::{ModelConfig, TimerModel};
use sim::{DMA_BASE, Sim, SimMmio};

#[allow(unused_imports)]
pub use hw::time::{ms, us};
#[allow(unused_imports)]
pub use hw::{Bound, wait};

pub type S = Sim<TimerModel>;
pub type Frame = MemFrame<SimMmio<TimerModel>>;
pub type Tmr = ArchTimer<Frame>;

/// The driver never waits; a test that waits *on* it names its wait here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimerPending;
impl hw::Label for TimerPending {
    const DEVICE: &'static str = "arm-timer-test";
    fn name(&self) -> &'static str {
        "TimerPending"
    }
}

/// A simulation around a model built from `cfg`, with the virtual timer attached.
pub fn world(cfg: ModelConfig) -> (S, Tmr) {
    world_with(cfg, Config::for_cpu(Timer::Virt, Some(0x411f_d071)))
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Tmr) {
    let sim = Sim::new(TimerModel::new(cfg), DMA_BASE);
    let timer = ArchTimer::new(MemFrame::new(sim.mmio()), config).expect("timer attaches");
    (sim, timer)
}

/// `__arch_timer_setup`'s register side: shut down, EL0 access set.
pub fn bring_up(timer: &Tmr) {
    timer.shutdown();
    timer.set_user_access();
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
