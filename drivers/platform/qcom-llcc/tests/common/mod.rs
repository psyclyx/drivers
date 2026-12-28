//! The cache of a Canoe with its windows.
#![allow(dead_code)]
use hw::{Mmio, mmio::Window, time::ms};
use qcom_llcc::{Config, Controller, Edac, Timeouts, Windows, table};
use qcom_llcc_model::{ALL, ANY, Model, WINDOW};
use sim::{DMA_BASE, Sim};

pub(crate) fn world() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
pub(crate) fn config() -> Config<'static> {
    Config {
        slices: table::canoe(0),
        timeouts: Timeouts::LINUX,
    }
}
pub(crate) fn controller<M: Mmio>(m: &M) -> Controller<'static, Window<&M>> {
    let windows = Windows {
        bank0: m.window(0),
        any: m.window(ANY),
        all: m.window(ALL),
    };
    Controller::new(windows, config())
}
pub(crate) fn edac<M: Mmio>(m: &M) -> Edac<Window<&M>, 4> {
    Edac::new([0, 1, 2, 3].map(|n| m.window(n * WINDOW)), m.window(ANY))
}
/// Drive `f`, for at most a second of virtual time.
pub(crate) fn run<F: Future>(s: &Sim<Model>, f: F) -> F::Output {
    s.run_within(ms(1000), f).expect("hung")
}
