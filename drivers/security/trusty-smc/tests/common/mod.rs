#![allow(dead_code)]
use hw::{Bound, time::ms};
use sim::{Sim, SimDma, SimMmio};
use trusty_smc::{Config, Controller, Timeouts};
use trusty_smc_model::{Conduit, Model, ModelConfig};
pub(crate) type Host<'a> = Controller<Conduit<'a, SimMmio<Model>>, SimDma<Model>, 4>;
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}
pub(crate) fn world_with(config: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(config), hw::BusAddr(0x1_4000_0000))
}
pub(crate) const fn fast() -> Timeouts {
    Timeouts {
        service: Bound::new(ms(14), ms(1)),
        max_backoff: ms(4),
        idle: Bound::new(ms(5), ms(1)),
    }
}
pub(crate) fn host(s: &Sim<Model>, cfg: Config) -> Host<'_> {
    Controller::new(
        Conduit::new(s, s.mmio()),
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
        cfg,
    )
}
pub(crate) fn bring_up(s: &Sim<Model>) -> Host<'_> {
    let mut t = host(
        s,
        Config {
            timeouts: fast(),
            ..Config::LINUX
        },
    );
    t.start(s).unwrap();
    t
}
