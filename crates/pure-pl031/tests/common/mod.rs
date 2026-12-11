//! Shared scaffolding: a simulated PL031 and a driver attached to it.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_pl031::quirks::Variant;
use pure_pl031::{Config, DateTime, Rtc};
use pure_pl031_model::{ModelConfig, RtcModel};
use pure_sim::{BusAddr, Sim, SimMmio};

pub type S = Sim<RtcModel>;
pub type R = Rtc<SimMmio<RtcModel>>;

pub fn secs(n: u64) -> Duration {
    Duration::from_secs(n)
}
pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// A simulation around a model of `variant`, with the driver attached
/// through `Config::for_regs` (the PeriphID path).
pub fn world(variant: Variant) -> (S, R) {
    world_with(ModelConfig {
        variant,
        ..ModelConfig::default()
    })
}

pub fn world_with(cfg: ModelConfig) -> (S, R) {
    let sim = Sim::new(RtcModel::new(cfg), BusAddr(0x1000_0000));
    let config = Config::for_regs(&sim.mmio()).expect("a PL031 PeriphID");
    let rtc = Rtc::new(sim.mmio(), config).expect("rtc attaches");
    (sim, rtc)
}

/// `pl031_probe`'s register side.
pub fn bring_up(rtc: &R) -> bool {
    rtc.probe()
}

pub const NOW: DateTime = DateTime {
    year: 2026,
    month: 11,
    day: 14,
    hour: 3,
    min: 46,
    sec: 7,
};

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};
