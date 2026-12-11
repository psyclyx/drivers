//! D5.4: the control futures are `Send` when the caller's register type is
//! `Send + Sync`, and their sizes (recorded in the README).

use hw::testing::{assert_send, assert_sync};
use hw::{Mmio, NopHal, PciId, PciKey};
use i2c::{Addr, I2c, Msg};
use i2c_designware::{Config, Controller};

/// A register window with no state that reads as a DesignWare controller
/// (`IC_COMP_TYPE` only, which `Controller::new` checks): `Send + Sync`,
/// unlike `ArrayMmio`. Not `hw::testing::ZeroMmio`, which would fail that
/// check.
#[derive(Clone, Copy)]
struct Regs;
impl Mmio for Regs {
    fn read32(&self, offset: usize) -> u32 {
        if offset == i2c_designware::regs::IC_COMP_TYPE.offset {
            i2c_designware::regs::COMP_TYPE_VALUE
        } else {
            0
        }
    }
    fn write32(&self, _: usize, _: u32) {}
    fn read16(&self, _: usize) -> u16 {
        0
    }
    fn write16(&self, _: usize, _: u16) {}
    fn read8(&self, _: usize) -> u8 {
        0
    }
    fn write8(&self, _: usize, _: u8) {}
}

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x8086, 0x51e8))).unwrap();
    let mut dw = Controller::new(Regs, cfg).unwrap();
    let f = dw.init(&hal);
    assert_send(&f);
    std::println!("init: {} bytes", size_of_val(&f));
    drop(f);
    let mut b = [0u8; 2];
    let mut msgs = [
        Msg::write(Addr::new(0x50), &[0]),
        Msg::read(Addr::new(0x50), &mut b),
    ];
    let f = dw.transfer(&hal, &mut msgs);
    assert_send(&f);
    std::println!("transfer: {} bytes", size_of_val(&f));
    drop(f);
    let irq = dw.irq_handle();
    assert_send(&irq);
    assert_sync(&irq);
}
