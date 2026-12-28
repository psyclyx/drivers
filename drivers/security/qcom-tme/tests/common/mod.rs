//! An engine in the simulator and the channel to it.
#![allow(dead_code)]
use hw::{BusAddr, Mmio};
use qcom_ipcc::{Config, Controller as Ipcc, Doorbell};
use qcom_tme::{Controller, Timeouts};
use qcom_tme_model::{LEN, Model, ModelConfig, ROUTE};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub(crate) fn bell<M: Mmio + Clone>(
    s: &Sim<Model>,
    regs: M,
) -> Result<Doorbell<M>, qcom_ipcc::Error> {
    let mut ipcc = Ipcc::new(regs, Config::MPROC)?;
    ipcc.start(s)?;
    ipcc.doorbell(ROUTE)
}
pub(crate) type Channel = Controller<SimMmio<Model>, SimDma<Model>>;
pub(crate) fn off(cfg: ModelConfig) -> (Sim<Model>, Channel) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let memory = s.alloc(LEN, 4096);
    let c = Controller::new(bell(&s, s.mmio()).unwrap(), memory, Timeouts::LINUX).unwrap();
    (s, c)
}
pub(crate) fn boot(s: &Sim<Model>) {
    s.with_device(|d, cx| d.boot(cx.bus(), BusAddr(DMA_BASE.0)));
}
