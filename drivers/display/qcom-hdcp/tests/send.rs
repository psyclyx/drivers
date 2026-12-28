//! Futures can move between threads. Prints their sizes.
mod common;
use common::*;
use hw::{NopHal, testing::assert_send};
use qcom_hdcp::{Config, Controller, Scratch};
fn measure(name: &str, f: &(impl Future + Send)) {
    assert_send(f);
    println!("{name} {}", size_of_val(f));
}
#[test]
fn futures() {
    let mut scratch = Scratch::EMPTY;
    let mut a = wire(true);
    let mut c = Controller::new(trusted(true), &mut scratch, Config::LINUX).unwrap();
    assert_send(&c);
    measure("provisioned", &c.provisioned(&NopHal));
    measure("start", &c.start(&NopHal));
    measure("authenticate", &c.authenticate(&NopHal, &mut a));
    measure("check", &c.check(&NopHal, &mut a));
    measure("stop", &c.stop(&NopHal));
}
