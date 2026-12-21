//! Shared PMU fixtures.
use arm_cmn::{Controller, Kind, Selector};
use arm_cmn_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) type Owner = Controller<SimMmio<Model>, 64, 16, 16>;
pub(crate) fn world_with(cfg: ModelConfig) -> (Sim<Model>, Owner) {
    let mapping = cfg.mapping();
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let c = Controller::new(s.mmio(), mapping);
    (s, c)
}
pub(crate) fn world() -> (Sim<Model>, Owner) {
    world_with(ModelConfig::default())
}
pub(crate) fn bring_up(cfg: ModelConfig) -> (Sim<Model>, Owner) {
    let (s, mut c) = world_with(cfg);
    c.start(&s).unwrap();
    (s, c)
}
pub(crate) const fn selector(kind: Kind, event: u8) -> Selector {
    Selector {
        kind,
        event,
        occupancy: 0,
    }
}
