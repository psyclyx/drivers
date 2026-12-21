//! Compile-time Send checks through the GPIO SPMI adapter.
mod common;
use common::*;
use exynos_pinctrl::{Controller as Bank, Group};
use gpio::Line;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use spmi_bitbang::{Config as BusConfig, Controller as Host, Timeouts};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let group = Group::Peric0;
    let mut bank = Bank::new(ZeroMmio, group);
    let line = |bit| Line {
        pin: group.pin(0, bit).unwrap(),
        active_low: false,
    };
    let mut host = Host::new(BusConfig {
        clock: line(4),
        data: line(1),
        timeouts: Timeouts::LINUX,
    })
    .unwrap();
    let mut bus = host.port(&mut bank);

    let mut c = cp_pmic::Controller::new(config()).unwrap();
    measure("otp_version", c.otp_version(&mut bus, &NopHal));
    measure("warm_reset", c.warm_reset(&mut bus, &NopHal));
    measure("resume", c.resume(&mut bus, &NopHal));
}
