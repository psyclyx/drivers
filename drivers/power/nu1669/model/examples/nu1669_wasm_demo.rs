//! Receive power, charge directly and stop on an overcurrent reading.
use gpio::{Gpio, Line};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use nu1669::{Config, Controller, Enable, Fault, Limits, Sample, Trip};
use nu1669_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};

struct Pin(bool);
impl Gpio for Pin {
    type Pin = ();
    type Error = ();
    fn set(&mut self, (): (), high: bool) -> Result<(), ()> {
        self.0 = high;
        Ok(())
    }
    fn get(&self, (): ()) -> Result<bool, ()> {
        Ok(self.0)
    }
}
fn main() {
    let addr = Addr::new(0x36);
    let good = Sample {
        output_mv: 12_000,
        output_ma: 900,
        rectifier_mv: 12_300,
        junction: 45,
        ..Sample::default()
    };
    let mut model = Model::new(ModelConfig::default());
    model.measure(good);
    let mut b = SimI2c::new(TargetBus::new().with(addr, model));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pin = Pin(true);
    let mut rx = Enable {
        gpio: &mut pin,
        line: Line {
            pin: (),
            active_low: true,
        },
    };
    let limits = Limits {
        output_mv: 20_000,
        rectifier_mv: 22_000,
        output_ma: 2_500,
        junction: 100,
    };
    let mut c = Controller::new(Config::new(addr, limits)).unwrap();
    s.run(c.start(&mut b, &s, &mut rx)).unwrap();
    s.run(c.direct(&mut b, &s, &mut rx)).unwrap();
    let hot = Sample {
        output_ma: 3_000,
        ..good
    };
    b.bus.target_mut::<Model>(addr).unwrap().measure(hot);
    assert_eq!(
        s.run(c.supervise(&mut b, &s, &mut rx)),
        Err(Fault::Tripped(Trip::Current).into())
    );
    assert!(pin.0);
    println!("nu1669 cut power on overcurrent");
}
