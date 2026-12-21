//! Compile-time Send and debug future placement.
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use qcom_eud::{Config, Controller};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn service_futures_are_send() {
    let mut c = Controller::new(ZeroMmio, Config::DIRECT).unwrap();
    let mut s = scm_model::Model::default();
    let mut clock = async |_| true;
    measure("start", c.start(&NopHal, &mut s, &mut clock));
    measure("service", c.service(&NopHal));
    measure("suspend", c.suspend(&NopHal, &mut clock));
    measure("resume", c.resume(&NopHal, &mut clock));
    measure("release", c.release(&NopHal, &mut s));
    measure("stop", c.stop(&NopHal, &mut clock));
}
