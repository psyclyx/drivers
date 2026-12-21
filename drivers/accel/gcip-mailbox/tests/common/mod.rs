//! Shared synthetic DMA worlds for mailbox and removal tests.
use gcip_mailbox::{Config, Controller, Port, Result, Timeouts};
use gcip_mailbox_model::{Model, ModelConfig};
use hw::{Bound, Mmio, time::us};
use sim::{DMA_BASE, Sim, SimDma};
pub(crate) type Core<M, const N: usize> = Controller<M, SimDma<Model>, N>;

pub(crate) fn world(port: Port) -> Sim<Model> {
    world_with(ModelConfig::new(port))
}
pub(crate) fn world_with(config: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(config), DMA_BASE)
}
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        space: Bound::new(us(100), us(5)),
        response: Bound::new(us(250), us(5)),
    }
}
pub(crate) fn cfg(port: Port) -> Config {
    Config {
        timeouts: fast(),
        extra: if port == Port::Uci { 256 } else { 0 },
        ..Config::new(port, 3)
    }
}
pub(crate) fn alloc(s: &Sim<Model>, len: usize) -> SimDma<Model> {
    let d = s.alloc(len, 64);
    s.with_device(|m, _| m.map(&d));
    d
}
pub(crate) fn open<M: Mmio, const N: usize>(
    s: &Sim<Model>,
    m: M,
    cfg: Config,
) -> Result<Core<M, N>> {
    let bytes = cfg.layout(N)?.bytes();
    Controller::new(m, alloc(s, bytes), cfg)
}
pub(crate) fn bring_up<M: Mmio, const N: usize>(
    s: &Sim<Model>,
    m: M,
    port: Port,
) -> Result<Core<M, N>> {
    let mut c = open(s, m, cfg(port))?;
    c.start(s)?;
    Ok(c)
}
