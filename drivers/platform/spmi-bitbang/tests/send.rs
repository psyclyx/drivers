//! Compile-time Send checks over the pin controller.
use exynos_pinctrl::{Controller as Bank, Group};
use gpio::Line;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use spmi::{Data, Peripheral};
use spmi_bitbang::{Address, Config, Controller, Timeouts};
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
    let mut c = Controller::new(Config {
        clock: line(4),
        data: line(1),
        timeouts: Timeouts::LINUX,
    })
    .unwrap();
    let mut port = c.port(&mut bank);
    let p = Peripheral::new(9, 23).unwrap();
    measure(
        "transaction",
        port.transaction(&NopHal, 14, Address::Extended(2), Data::Write(&[0])),
    );
    measure("read", p.read(&mut port, &NopHal, 0, &mut [0; 8]));
    measure("write", p.write(&mut port, &NopHal, 0, &[0; 8]));
}
