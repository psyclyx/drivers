//! Common simulation helpers.
#![allow(dead_code)]
use cirrus_dsp::{Algorithm, Firmware, Register};
use cirrus_dsp_model::{Target, mapped::Mapped};
use cs40l26::{Boot, Config, Controller, Image, Timeouts, error::Vocab};
use cs40l26_model::{Fault, Haptic, ModelConfig, image};
use hw::{Bound, time::us};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) type World = Sim<Target<Haptic>>;
pub(crate) type Port = Mapped<SimMmio<Target<Haptic>>, Vocab>;
pub(crate) fn config() -> Config {
    let short = Bound::new(us(100), us(10));
    Config {
        timeouts: Timeouts {
            boot: short,
            mailbox: short,
            lock: short,
            standby: short,
            wake: short,
            boost: us(20),
            asp: short,
            ..Timeouts::LINUX
        },
        ..cs40l26_model::config()
    }
}
pub(crate) fn input(bytes: &[u8]) -> Image<'_, 'static> {
    Image {
        boot: Boot::Patch,
        firmware: Firmware::parse(bytes).unwrap(),
        tuning: &[],
    }
}
pub(crate) fn setup<'a>(cfg: ModelConfig) -> (World, Port, Controller<'a>) {
    let s = Sim::new(Target::new(Haptic::new(cfg)), DMA_BASE);
    let io = Mapped::new(s.mmio());
    (s, io, Controller::new(config()).unwrap())
}
pub(crate) struct Files {
    pub(crate) bytes: Vec<u8>,
    pub(crate) algorithms: [Algorithm; 16],
}
impl Files {
    pub(crate) fn new(root: Algorithm) -> Self {
        Self {
            bytes: image::firmware(root),
            algorithms: [Algorithm::EMPTY; 16],
        }
    }
    pub(crate) fn app() -> Self {
        Self::new(image::ROOT)
    }
    pub(crate) fn run_with(&mut self, cfg: ModelConfig) -> (World, Port, Controller<'_>) {
        let (s, mut io, mut c) = setup(cfg);
        s.run(c.start(&mut io, &s)).unwrap();
        s.run(c.boot(
            &mut io,
            &s,
            input(&self.bytes),
            &mut self.algorithms,
            &mut [0; 512],
        ))
        .unwrap();
        (s, io, c)
    }
    pub(crate) fn run(&mut self) -> (World, Port, Controller<'_>) {
        self.run_with(ModelConfig::default())
    }
}
pub(crate) fn inject(s: &World, fault: Fault) {
    s.with_device(|d, _| d.device.inject(fault));
}
pub(crate) fn reg(s: &World, r: Register) -> u32 {
    s.with_device(|d, _| d.device.mem.get(r))
}
pub(crate) fn set(s: &World, r: Register, v: u32) {
    s.with_device(|d, _| d.device.mem.set(r, v));
}
