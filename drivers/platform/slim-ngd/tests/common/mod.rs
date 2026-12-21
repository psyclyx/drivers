#![allow(dead_code)]
use dma::bam::Descriptor;
use hw::{
    Bound, Mmio,
    mmio::Window,
    time::{ms, us},
};
use qcom_bam::{Buffer, Config as BamConfig, Controller as Bam, Layout};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use slim_ngd::{Config, Controller, Pio, Queues, Receiver, Retries, Timeouts};
use slim_ngd_model::{BAM, Model, ModelConfig, Service, Stack};
use slimbus::{Elemental, Logical};

pub(crate) const EA: Elemental = Elemental::new(0x1177, 0x3210, 4, 6);
pub(crate) fn la() -> Logical {
    Logical::new(0x15).unwrap()
}
pub(crate) fn config(model: ModelConfig) -> Config {
    let mut cfg = Config::new(model.id, model.framer);
    let t = Bound::new(ms(1), us(50));
    cfg.timeouts = Timeouts {
        qmi: t,
        capability: t,
        tx: t,
        reply: t,
        retry: us(100),
    };
    cfg.dialect = model.dialect;
    cfg.retries = Retries {
        power: 1,
        capability: 1,
        report: 1,
    };
    cfg
}
pub(crate) fn fast() -> Config {
    config(ModelConfig::default())
}
pub(crate) fn model(cfg: ModelConfig) -> Model {
    let mut model = Model::new(cfg);
    model.bus.attach(EA, la()).information.insert(0x31, 0xf5);
    model
}
pub(crate) type World = Sim<Model>;
pub(crate) type PioHost = Controller<SimMmio<Model>, Pio>;
pub(crate) fn world() -> World {
    Sim::new(model(ModelConfig::default()), DMA_BASE)
}
pub(crate) fn up(s: &World, service: &mut Service) -> PioHost {
    let mut c = Controller::new(s.mmio(), Pio, fast()).unwrap();
    s.run(c.start(service, s)).unwrap();
    c
}
pub(crate) type WorldDma = Sim<Stack>;
type BufferDma = SimDma<Stack>;
type Buffers<'a> = [Buffer<'a, BufferDma>; 2];
pub(crate) type Engine<'a, M> = Bam<'a, Window<M>, BufferDma>;
pub(crate) type Backend<'a, M> = Queues<Engine<'a, M>, BufferDma>;
pub(crate) type Host<'a, M> = Controller<M, Backend<'a, M>>;
pub(crate) const EE: u8 = 1;
pub(crate) const LAYOUT: Layout = Layout::V1_7;
pub(crate) fn world_dma(cfg: ModelConfig) -> WorldDma {
    let mut bam = qcom_bam_model::ModelConfig::new(LAYOUT, EE);
    bam.enabled = true;
    Sim::new(Stack::new(model(cfg), bam), DMA_BASE)
}
pub(crate) struct Slots(pub(crate) [[Descriptor; 12]; 2]);
impl Slots {
    pub(crate) const fn new() -> Self {
        Self([[Descriptor::EMPTY; 12]; 2])
    }
    pub(crate) fn buffers(&mut self, s: &WorldDma) -> Buffers<'_> {
        self.0
            .each_mut()
            .map(|entries| Buffer::new(s.alloc(entries.len() * 8, 8), entries))
    }
    pub(crate) fn backend<M: Mmio>(
        &mut self,
        s: &WorldDma,
        m: M,
        mode: Option<Receiver>,
    ) -> Backend<'_, M> {
        let pipes = ModelConfig::default().pipes.unwrap();
        let cfg = BamConfig::remote(LAYOUT, EE, pipes.tx, pipes.rx);
        let bam = Bam::new(Window::new(m, BAM), self.buffers(s), cfg).unwrap();
        let tx = s.alloc(128, 32);
        match mode {
            None => Queues::tx_only(bam, pipes, tx).unwrap(),
            Some(mode) => Queues::new(bam, pipes, tx, s.alloc(8 * mode.bytes(), 32), mode).unwrap(),
        }
    }
    pub(crate) fn host(
        &mut self,
        s: &WorldDma,
        mode: Option<Receiver>,
    ) -> Host<'_, SimMmio<Stack>> {
        let q = self.backend(s, s.mmio(), mode);
        Controller::new(s.mmio(), q, fast()).unwrap()
    }
}
