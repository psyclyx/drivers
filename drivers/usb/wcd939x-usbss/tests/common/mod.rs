//! One switch on an ideal bus.
#![allow(dead_code, unreachable_pub)]
use hw::time::ms;
use i2c::Addr;
use i2c_model::SimI2c;
use sim::{DMA_BASE, FlatRegs, Sim};
use wcd939x_usbss::{Cable, Config, Controller, Mode, regs::Reg};
use wcd939x_usbss_model::{ModelConfig, Switch};
pub type S = Sim<FlatRegs>;
/// The phone's `wcd939x_i2c@e`.
pub const ADDRESS: Addr = Addr::new(0x0e);
pub struct World {
    pub h: S,
    pub b: SimI2c,
    pub c: Controller,
}
/// Run one operation within a virtual second.
#[macro_export]
macro_rules! go {
    ($w:ident.$op:ident($($arg:expr),*)) => {
        $w.h.run_within(hw::time::ms(1000), $w.c.$op(&mut $w.b, &$w.h $(, $arg)*)).expect("bounded")
    };
}
impl World {
    pub fn new(cfg: Config, model: ModelConfig) -> Self {
        Self {
            h: Sim::new(FlatRegs::new(0), DMA_BASE),
            b: SimI2c::new(Switch::new(model).bus(ADDRESS)),
            c: Controller::new(cfg).unwrap(),
        }
    }
    pub fn up() -> Self {
        let mut w = Self::new(Config::new(ADDRESS), ModelConfig::default());
        w.start();
        w
    }
    pub fn start(&mut self) {
        self.h
            .run_within(ms(1000), self.c.start(&mut self.b, &self.h))
            .expect("bounded")
            .unwrap();
    }
    pub fn attach(&mut self, cable: Cable) {
        self.h
            .run_within(ms(1000), self.c.attach(&mut self.b, &self.h, cable))
            .expect("bounded")
            .unwrap();
    }
    pub fn detach(&mut self, cable: Cable) {
        self.h
            .run_within(ms(1000), self.c.detach(&mut self.b, &self.h, cable))
            .expect("bounded")
            .unwrap();
    }
    pub fn request(&mut self, mode: Mode) {
        self.h
            .run_within(ms(1000), self.c.request(&mut self.b, &self.h, mode))
            .expect("bounded")
            .unwrap();
    }
    pub fn chip(&mut self) -> &mut Switch {
        self.b.bus.target_mut(ADDRESS).unwrap()
    }
    #[track_caller]
    pub fn expect(&mut self, regs: &[(Reg, u8)]) {
        for &(reg, value) in regs {
            assert_eq!(self.chip().get(reg), value, "{reg:?}");
        }
        assert_eq!(self.chip().hot(), 0);
    }
}
