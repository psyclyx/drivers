//! Shared pins, limits and bounded runs.
#![allow(dead_code, unreachable_pub, reason = "each test binary uses a part")]
use core::future::Future;
use gpio::{Gpio, Line};
use hw::time::ms;
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use nu1669::{Config, Controller, Enable, Limits, Sample};
use nu1669_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};

pub const ADDR: Addr = Addr::new(0x36);
pub type S = Sim<FlatRegs>;
/// RX enable starts high, which is off.
pub struct Pins {
    pub high: bool,
    pub fail: bool,
}
impl Default for Pins {
    fn default() -> Self {
        Self {
            high: true,
            fail: false,
        }
    }
}
impl Pins {
    pub const fn enabled(&self) -> bool {
        !self.high
    }
    pub const fn lend(&mut self) -> Enable<'_, Self> {
        Enable {
            gpio: self,
            line: Line {
                pin: (),
                active_low: true,
            },
        }
    }
}
impl Gpio for Pins {
    type Pin = ();
    type Error = ();
    fn set(&mut self, (): (), high: bool) -> Result<(), ()> {
        if self.fail {
            return Err(());
        }
        self.high = high;
        Ok(())
    }
    fn get(&self, (): ()) -> Result<bool, ()> {
        Ok(self.high)
    }
}
pub const LIMITS: Limits = Limits {
    output_mv: 20_000,
    rectifier_mv: 22_000,
    output_ma: 2_500,
    junction: 100,
};
pub const GOOD: Sample = Sample {
    output_mv: 12_000,
    output_ma: 900,
    rectifier_mv: 12_300,
    drop_mv: 40,
    direct_mv: 11_900,
    junction: 45,
};
pub fn setup(cfg: ModelConfig) -> (S, SimI2c, Pins, Controller) {
    let mut m = Model::new(cfg);
    m.measure(GOOD);
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(TargetBus::new().with(ADDR, m)),
        Pins::default(),
        Controller::new(Config::new(ADDR, LIMITS)).unwrap(),
    )
}
pub fn dev(b: &mut SimI2c) -> &mut Model {
    b.bus.target_mut(ADDR).unwrap()
}
/// Let the firmware take the last buffered write.
pub fn settle(s: &S, b: &mut SimI2c) {
    run(s, hw::wait::delay(s, ms(2)));
    i2c_model::Target::tick(dev(b), s.now());
}
/// Nothing here takes a second of virtual time.
pub fn run<T>(s: &S, f: impl Future<Output = T>) -> T {
    s.run_within(ms(1000), f).expect("virtual time bound")
}
