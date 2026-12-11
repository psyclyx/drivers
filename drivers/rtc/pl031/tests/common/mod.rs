//! Shared scaffolding: a simulated PL031 and a driver attached to it.
#![allow(dead_code, unreachable_pub)]

#[allow(unused_imports)]
pub use hw::time::{ms, s as secs};
use pl031::quirks::{self, Variant};
use pl031::{AmbaId, Config, Controller, RtcTime};
use pl031_model::{ModelConfig, RtcModel};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<RtcModel>;
pub type R = Controller<SimMmio<RtcModel>>;

/// The PeriphID path a probe without a firmware-supplied id takes: the id
/// read from the page, then the `pl031_ids[]` row.
pub fn probe_config(regs: &impl hw::Mmio) -> pl031::Result<Config> {
    Config::for_amba_checked(AmbaId::identify(regs)?)
}

/// The configuration Linux binds for a variant's PeriphID.
pub fn config(variant: Variant) -> Config {
    let vendor = match variant {
        Variant::Arm => quirks::ARM_PL031,
        Variant::StV1 => quirks::STV1_PL031,
        Variant::StV2 => quirks::STV2_PL031,
    };
    let id = quirks::PL031_IDS
        .iter()
        .find(|m| m.vendor == vendor)
        .map(|m| AmbaId(m.id))
        .unwrap();
    Config::for_amba(id).unwrap()
}

/// A simulation around a model of `variant`, with the driver attached
/// through the PeriphID path ([`probe_config`]).
pub fn world(variant: Variant) -> (S, R) {
    let model = ModelConfig {
        variant,
        ..ModelConfig::default()
    };
    let sim = Sim::new(RtcModel::new(model), DMA_BASE);
    let cfg = probe_config(&sim.mmio()).expect("a PL031 PeriphID");
    assert_eq!(cfg, config(variant));
    let rtc = Controller::new(sim.mmio(), cfg).expect("rtc attaches");
    (sim, rtc)
}

pub fn world_with(model: ModelConfig, cfg: Config) -> (S, R) {
    let sim = Sim::new(RtcModel::new(model), DMA_BASE);
    let rtc = Controller::new(sim.mmio(), cfg).expect("rtc attaches");
    (sim, rtc)
}

/// `pl031_probe`'s register side.
pub fn bring_up(rtc: &R) -> bool {
    rtc.enable().unwrap()
}

pub const NOW: RtcTime = RtcTime::new(2026, 11, 14, 3, 46, 7);

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
