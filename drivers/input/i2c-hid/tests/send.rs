//! D5.4: the control futures are `Send` over an adapter that is, and their
//! sizes (recorded in the README).
//!
//! The client has no register block, configuration space or DMA of its
//! own; its effects are the `Hal` and the adapter. The adapter here is the
//! one a kernel would use, `halos-i2c-designware`, over
//! `hw::testing::PresetMmio` (`ZeroMmio` with `IC_COMP_TYPE` reading
//! `DW_IC_COMP_TYPE_VALUE`, so it attaches), with `NopHal`: never polled.

use hw::NopHal;
use hw::testing::{PresetMmio, assert_send};
use i2c::{Addr, Client};
use i2c_designware::regs::{COMP_TYPE_VALUE, IC_COMP_TYPE};
use i2c_designware::{Config as DwConfig, Controller};
use i2c_hid::{Config, I2cHid, polled};

const ID: &[(usize, u32)] = &[(IC_COMP_TYPE.offset, COMP_TYPE_VALUE)];

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let mut bus = Controller::new(PresetMmio(ID), DwConfig::new(Some(133_000), 400_000))
        .expect("designware attaches");
    let mut dev = I2cHid::new(Client::new(Addr::new(0x2c)), Config::new(1)).unwrap();
    let f = dev.identify(&mut bus, &hal);
    assert_send(&f);
    std::println!("identify: {} bytes", size_of_val(&f));
    drop(f);
    let mut rdesc = [0u8; 64];
    let f = dev.parse(&mut bus, &hal, polled(), &mut rdesc);
    assert_send(&f);
    std::println!("parse: {} bytes", size_of_val(&f));
    drop(f);
    let mut buf = [0u8; 64];
    let f = dev.read_input(&mut bus, &hal, &mut buf);
    assert_send(&f);
    std::println!("read_input: {} bytes", size_of_val(&f));
}
