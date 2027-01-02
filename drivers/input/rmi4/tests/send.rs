//! The control futures are `Send` over an adapter that is, and their sizes
//! (recorded in the README).

use hw::NopHal;
use hw::testing::{ZeroConfig, ZeroMmio, assert_send};
use i2c::Client;
use i2c_i801::{Config as I801Config, Controller};
use rmi4::{ADDR, Config, Rmi4};

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let cfg = I801Config::for_pci(hw::PciKey::new(hw::PciId::new(0x8086, 0x2930))).unwrap();
    let mut bus = Controller::new(ZeroMmio, ZeroConfig, cfg).expect("attach");
    let mut pad = Rmi4::new(Client::new(ADDR), Config::SYNAPTICS).unwrap();
    let f = pad.start(&mut bus, &hal);
    assert_send(&f);
    std::println!("start: {} bytes", size_of_val(&f));
    drop(f);
    let f = pad.attention(&mut bus, &hal);
    assert_send(&f);
    std::println!("attention: {} bytes", size_of_val(&f));
}
