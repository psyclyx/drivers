//! Kernel-facing futures and debug sizes.
use gpio::Gpio;
use hw::{Kind, NopHal, testing::assert_send};
use s51xx_power::{Config, Controller, Operation, Signal};
use s51xx_power_model::ModelConfig;
struct Pins;
impl Gpio for Pins {
    type Pin = Signal;
    type Error = Kind;
    fn get(&self, _: Signal) -> Result<bool, Kind> {
        Ok(false)
    }
    fn set(&mut self, _: Signal, _: bool) -> Result<(), Kind> {
        Ok(())
    }
}
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn async_send() {
    let mut c = Controller::new(Config::new(ModelConfig::default().pins())).unwrap();
    let mut provider = async |_| Ok(());
    measure("start", c.start(&NopHal, &mut Pins, &mut provider));
    measure(
        "apply",
        c.apply(&NopHal, &mut Pins, &mut provider, Operation::Rom),
    );
    measure("idle", c.idle(&NopHal, &mut Pins, &mut provider, || false));
    measure("resume", c.resume(&NopHal, &mut Pins, &mut provider));
    measure("stop", c.stop(&NopHal, &mut Pins, &mut provider));
}
