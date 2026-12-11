//! The control futures are `Send` when the caller's register type is
//! `Send + Sync`, and their sizes (recorded in the README).

use hw::NopHal;
use hw::testing::{ZeroConfig, ZeroMmio, assert_send};
use intel_spi::wire::Dir;
use intel_spi::{Config, Controller, Data, Kind, MemOp};

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    // Broxton: a zero LVSCC needs the software sequencer, which it has.
    let mut spi = Controller::new(ZeroMmio, Config::platform(Kind::Bxt).writeable()).unwrap();
    spi.init_pci(&hal, &ZeroConfig);
    spi.init(&hal).unwrap();
    assert_send(&spi);

    let f = spi.probe_layout(&hal);
    assert_send(&f);
    std::println!("probe_layout: {} bytes", size_of_val(&f));
    drop(f);
    let f = spi.probe_flash(&hal);
    assert_send(&f);
    std::println!("probe_flash: {} bytes", size_of_val(&f));
    drop(f);
    let mut buf = [0u8; 64];
    let f = spi.read(&hal, 0, &mut buf);
    assert_send(&f);
    std::println!("read: {} bytes", size_of_val(&f));
    drop(f);
    let f = spi.write(&hal, 0, &[0; 4]);
    assert_send(&f);
    std::println!("write: {} bytes", size_of_val(&f));
    drop(f);
    let f = spi.erase(&hal, 0, 4096);
    assert_send(&f);
    std::println!("erase: {} bytes", size_of_val(&f));
    drop(f);
    let f = spi.exec(&hal, MemOp::new(0x9f, 0, Dir::In), 0, Data::In(&mut buf));
    assert_send(&f);
    std::println!("exec: {} bytes", size_of_val(&f));
    drop(f);
    let f = spi.wait_ready(&hal);
    assert_send(&f);
    std::println!("wait_ready: {} bytes", size_of_val(&f));
}
