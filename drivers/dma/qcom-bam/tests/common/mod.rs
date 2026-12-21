#![allow(dead_code)]
use dma::bam::Descriptor;
use hw::{
    Bound, BusAddr,
    time::{ms, us},
};
use qcom_bam::{Buffer, Config, Controller, Layout, Timeouts};
use qcom_bam_model::{BamModel, ModelConfig, Peripheral};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub(crate) type World = Sim<BamModel>;
pub(crate) type Host<'a> = Controller<'a, SimMmio<BamModel>, SimDma<BamModel>>;
pub(crate) const TX: u8 = 2;
pub(crate) const RX: u8 = 3;
pub(crate) const EE: u8 = 1;
pub(crate) const LAYOUT: Layout = Layout::V1_7;
pub(crate) const HIGH: BusAddr = BusAddr(0x9_8000_0000);
pub(crate) const MODEL: ModelConfig = ModelConfig::new(LAYOUT, EE);
pub(crate) fn config() -> Config {
    let mut cfg = Config::local(LAYOUT, EE, TX, RX);
    let bound = Bound::new(ms(1), us(10));
    cfg.timeouts = Timeouts {
        state: bound,
        drain: bound,
    };
    cfg.channels[0].group = 5;
    cfg.channels[1].group = 5;
    cfg
}
pub(crate) fn world_with(cfg: ModelConfig, base: BusAddr) -> World {
    Sim::new(BamModel::new(cfg, Peripheral::default()), base)
}
pub(crate) fn world() -> World {
    world_with(MODEL, DMA_BASE)
}
pub(crate) struct Slots<const N: usize = 8>(pub(crate) [[Descriptor; N]; 2]);
impl<const N: usize> Slots<N> {
    pub(crate) const fn new() -> Self {
        Self([[Descriptor::EMPTY; N]; 2])
    }
    pub(crate) fn buffers(&mut self, s: &World) -> [Buffer<'_, SimDma<BamModel>>; 2] {
        self.0
            .each_mut()
            .map(|entries| Buffer::new(s.alloc(N * 8, 8), entries))
    }
    pub(crate) fn host(&mut self, s: &World, cfg: Config) -> Host<'_> {
        Controller::new(s.mmio(), self.buffers(s), cfg).unwrap()
    }
    pub(crate) fn up(&mut self, s: &World) -> Host<'_> {
        let mut host = self.host(s, config());
        s.run(host.start(s)).unwrap();
        host
    }
}
