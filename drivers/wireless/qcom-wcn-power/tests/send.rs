//! Every operation may move between threads.
mod common;
use common::*;
use hw::{NopHal, testing::assert_send};
use qcom_wcn_power::Client;
fn measured(name: &str, fut: impl Future + Send) {
    assert_send(&fut);
    println!("{name} {}", size_of_val(&fut));
    drop(fut);
}
#[test]
fn futures_are_send() {
    let (_, mut b, mut c) = world();
    let h = NopHal;
    measured("configure", c.configure(&mut b, &h));
    measured("wlan_on", c.wlan_on(&mut b, &h));
    measured("wlan_ready", c.wlan_ready(&mut b, &h));
    measured("wlan_off", c.wlan_off(&mut b, &h));
    measured("retrain", c.retrain(&mut b, &h));
    measured("trim", c.trim(&mut b, &h, &[]));
    measured("bandwidth", c.bandwidth(&mut b, &h, 1));
    measured("device_sol", c.device_sol(&mut b, &h));
    measured("host_sol", c.host_sol(&mut b, &h));
    measured("bluetooth_on", c.bluetooth_on(&mut b, &h));
    measured("bluetooth_retain", c.bluetooth_retain(&mut b, &h, true));
    measured("bluetooth_off", c.bluetooth_off(&mut b, &h));
    measured("client_on", c.client_on(&mut b, &h, Client::Uwb));
    measured("client_off", c.client_off(&mut b, &h, Client::Uwb));
    println!("controller {}", size_of_val(&c));
}
