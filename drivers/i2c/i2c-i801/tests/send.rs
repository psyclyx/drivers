//! D5.4: the control futures are `Send` when the caller's register and
//! configuration-space types are `Send + Sync`, and their sizes (recorded
//! in the README).

use hw::testing::{ZeroConfig, ZeroMmio, assert_send, assert_sync};
use hw::{NopHal, PciId, PciKey};
use i2c::{Addr, Client, Data, Protocol, ReadWrite, Smbus, Xfer};
use i2c_i801::{Config, Controller};

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x8086, 0x2930))).unwrap();
    let mut smbus = Controller::new(ZeroMmio, ZeroConfig, cfg).unwrap();
    let x = Xfer::new(Addr::new(0x50), ReadWrite::Read, 0, Protocol::BlockData);
    let mut d = Data::new();
    let f = smbus.smbus_xfer(&hal, &x, &mut d);
    assert_send(&f);
    std::println!("smbus_xfer: {} bytes", size_of_val(&f));
    drop(f);
    let spd = Client::new(Addr::new(0x50));
    let f = spd.read_byte_data(&mut smbus, &hal, 0);
    assert_send(&f);
    std::println!("Client::read_byte_data: {} bytes", size_of_val(&f));
    drop(f);
    let irq = smbus.irq_handle();
    assert_send(&irq);
    assert_sync(&irq);
}
