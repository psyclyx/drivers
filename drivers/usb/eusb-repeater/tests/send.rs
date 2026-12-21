//! Suspendable I²C request futures.
mod common;
use common::*;
use eusb_repeater::Controller;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
fn measured(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn send_futures() {
    let mut c = Controller::new(config()).unwrap();
    let mut b = exynos_usi::Controller::new(ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    measured("supply", c.supply(&mut b, &NopHal, true, true));
    measured("start", c.start(&mut b, &NopHal));
    measured("stop", c.stop(&mut b, &NopHal));
    measured("monitor", c.monitor(&mut b, &NopHal));
    measured("resume", c.resume(&mut b, &NopHal));
}
