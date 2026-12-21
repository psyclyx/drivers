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

    let mut c = s5910::Controller::new(config()).unwrap();
    measure("mode", c.low_power_mode(&mut bus, &NopHal));
    measure("turn_on", c.turn_on(&mut bus, &NopHal));
    measure("shutdown", c.shutdown(&mut bus, &NopHal));
    measure("restart", c.restart(&mut bus, &NopHal));
    measure("resume", c.resume(&mut bus, &NopHal));
    measure(
        "request",
        clock::Provider::request(&mut c, &mut bus, &NopHal, (), clock::Demand::Gate),
    );
}
