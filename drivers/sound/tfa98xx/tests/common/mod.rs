//! Shared fixtures.
#![allow(dead_code)]
use i2c_model::{Indexed, SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
use tfa98xx::{Container, Controller, container::Device};
use tfa98xx_model::{Amplifier, CONFIG, ModelConfig, target};

pub(crate) const PARTS: [ModelConfig; 3] = [
    ModelConfig::TFA9865,
    ModelConfig::TFA9873,
    ModelConfig::TFA9874,
];
pub(crate) struct Rig {
    pub(crate) s: Sim<FlatRegs>,
    pub(crate) bus: SimI2c,
    pub(crate) c: Controller,
}
impl Rig {
    pub(crate) fn new(cfg: ModelConfig) -> Self {
        Self {
            s: Sim::new(FlatRegs::new(0), DMA_BASE),
            bus: SimI2c::new(TargetBus::new().with(CONFIG.addr, target(cfg))),
            c: Controller::new(CONFIG).unwrap(),
        }
    }
    /// Identified.
    pub(crate) fn ready(cfg: ModelConfig) -> Self {
        let mut r = Self::new(cfg);
        r.s.run(r.c.probe(&mut r.bus, &r.s)).unwrap();
        r
    }
    pub(crate) fn amp(&mut self) -> &mut Amplifier {
        &mut self
            .bus
            .bus
            .target_mut::<Indexed<Amplifier, 2>>(CONFIG.addr)
            .unwrap()
            .device
    }
    pub(crate) fn start(&mut self, d: &Device<'_>, profile: u8) -> tfa98xx::Result<()> {
        self.s.run(self.c.start(&mut self.bus, &self.s, d, profile))
    }
    pub(crate) fn select(&mut self, d: &Device<'_>, profile: u8, step: u8) -> tfa98xx::Result<()> {
        self.s
            .run(self.c.select(&mut self.bus, &self.s, d, profile, step))
    }
    pub(crate) fn stop(&mut self) -> tfa98xx::Result<()> {
        self.s.run(self.c.stop(&mut self.bus, &self.s))
    }
    pub(crate) fn mute(&mut self, on: bool) -> tfa98xx::Result<()> {
        self.s.run(self.c.mute(&mut self.bus, &self.s, on))
    }
    pub(crate) fn status(&mut self) -> tfa98xx::Result<tfa98xx::Status> {
        self.s.run(self.c.status(&mut self.bus, &self.s))
    }
}
pub(crate) fn device(file: &[u8]) -> Device<'_> {
    Container::parse(file).unwrap().device(CONFIG.addr).unwrap()
}
