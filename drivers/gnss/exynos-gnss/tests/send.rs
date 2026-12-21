//! Future Send and size with real SPI and pin controllers.
mod common;
use common::SPI;
use exynos_gnss::{Config, Controller, Pins, Queue};
use exynos_pinctrl::{Controller as Bank, Group};
use exynos_usi::Controller as Host;
use gpio::Line;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
fn check(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let group = Group::Peric0;
    let line = |n| Line {
        pin: group.pin(0, n).unwrap(),
        active_low: false,
    };
    let pins = Pins {
        host: line(0),
        ready: line(1),
    };
    let mut c = Controller::new(Config::new(SPI, pins)).unwrap();
    let mut bank = Bank::new(ZeroMmio, group);
    let mut bus = Host::new(ZeroMmio, exynos_usi_model::SPI_CONFIG).unwrap();
    check(
        "exchange",
        c.exchange(&mut bus, &mut bank, &NopHal, &[0], &mut [0; 4]),
    );
    check(
        "finish",
        c.finish(&mut bus, &mut bank, &NopHal, &[0], &mut [0; 4]),
    );
    check(
        "receive",
        c.receive(&mut bus, &mut bank, &NopHal, &mut [0; 64]),
    );
    let mut tx = [0; 64];
    let mut rx = [0; 128];
    let mut lengths = [0; 2];
    let mut q = Queue::new(&mut tx, &mut rx, &mut lengths).unwrap();
    check("pump", q.pump(&mut c, &mut bus, &mut bank, &NopHal));
    check(
        "preempt",
        q.pump_while(&mut c, &mut bus, &mut bank, &NopHal, |bytes| bytes < 128),
    );
}
