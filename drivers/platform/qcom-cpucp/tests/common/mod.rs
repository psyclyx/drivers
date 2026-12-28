//! A processor with its windows.
#![allow(dead_code)]
use hw::{Mmio, mmio::Window, time::ms};
use qcom_cpucp::{Agent, Config, Perf, Sender, Vendor};
use qcom_cpucp_model::{Model, ModelConfig, REQUESTS, TX};
use sim::{DMA_BASE, Sim};

pub(crate) fn world() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
/// CPUCP has longer channels than a PDP.
pub(crate) fn cpucp() -> Sim<Model> {
    let cfg = ModelConfig {
        bytes: 0x200,
        ..ModelConfig::default()
    };
    Sim::new(Model::new(cfg), DMA_BASE)
}
pub(crate) type Port<'a, M> = Window<&'a M>;
pub(crate) fn perf<M: Mmio>(m: &M) -> Perf<Port<'_, M>, Port<'_, M>> {
    let bell = Sender::new(m.window(TX));
    Perf::new(Agent::new(m.window(REQUESTS), bell, Config::CANOE_PDP))
}
pub(crate) fn vendor<M: Mmio>(m: &M) -> Vendor<Port<'_, M>, Port<'_, M>> {
    let bell = Sender::new(m.window(TX));
    Vendor::new(Agent::new(m.window(REQUESTS), bell, Config::CANOE_CPUCP))
}
/// Drive `f`, for at most ten seconds of virtual time.
pub(crate) fn run<F: Future>(s: &Sim<Model>, f: F) -> F::Output {
    s.run_within(ms(10_000), f).expect("hung")
}
