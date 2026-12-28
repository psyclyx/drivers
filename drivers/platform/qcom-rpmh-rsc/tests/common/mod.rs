//! Shared set-up.
#![allow(dead_code, missing_docs)]
use qcom_rpmh_rsc::{Config, Controller, Timeouts};
use qcom_rpmh_rsc_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) type World = (Sim<Model>, Controller<SimMmio<Model>, 32, 48>);
/// Short bounds, so that failures end soon.
pub(crate) fn fast() -> Timeouts {
    use hw::{Bound, time::us};
    Timeouts {
        latch: Bound::new(us(20), us(1)),
        response: Bound::new(us(2000), us(10)),
        ..Timeouts::LINUX
    }
}
pub(crate) fn world_with(mut cfg: ModelConfig) -> World {
    cfg.platform.timeouts = fast();
    let h = Sim::new(Model::new(cfg), DMA_BASE);
    let c = Controller::new(h.mmio(), cfg.platform).unwrap();
    (h, c)
}
pub(crate) fn bring_up(cfg: ModelConfig) -> World {
    let (h, mut c) = world_with(cfg);
    c.start(&h).unwrap();
    (h, c)
}
pub(crate) fn world() -> World {
    bring_up(ModelConfig::APPS)
}
/// An RSC without TCSes of its own for active requests.
pub(crate) fn borrowing() -> ModelConfig {
    use qcom_rpmh_rsc::tcs::Kind;
    let platform = Config {
        first: [
            (Kind::Active, 0),
            (Kind::Sleep, 1),
            (Kind::Wake, 1),
            (Kind::Control, 1),
            (Kind::FastPath, 0),
        ],
        ..Config::SM8850_APPS
    };
    ModelConfig {
        platform,
        tcs: 2,
        solver: true,
        ..ModelConfig::APPS
    }
}
