//! Synthetic protected and local routes.
#![allow(dead_code, unreachable_pub)]
use qcom_eud::{Cable, Config, Controller, Route};
use qcom_eud_model::{Model, ModelConfig, Monitor, clock};
use sim::{DMA_BASE, Sim, SimMmio};
pub type S = Sim<Model>;
pub type C = Controller<SimMmio<Model>>;
pub const PROTECTED: Config = Config {
    mask: 0x28,
    manager: Some(0x1000),
    check: Some(0x2000),
    clock: true,
    ..Config::DIRECT
};
pub fn world(cfg: ModelConfig) -> (S, C) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let c = Controller::new(s.mmio(), cfg.config).unwrap();
    (s, c)
}
pub fn protected() -> (S, C) {
    world(ModelConfig {
        config: PROTECTED,
        ..ModelConfig::default()
    })
}
pub fn start(s: &S, c: &mut C) {
    assert_eq!(
        s.run(c.start(s, &mut Monitor(s), &mut clock(s))),
        Ok(Route::Firmware(Cable::HANDOFF))
    );
}
pub fn clean(s: &S) {
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}
