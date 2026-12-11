//! D5.4: the control future is `Send` when the caller's register type is
//! `Send + Sync`, and its size (recorded in the README).

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{Mmio, NopHal};
use pl011::{Config, Port};

/// A register window with no state: `Send + Sync`, unlike `ArrayMmio`
/// (whose `Cell`s make a future holding `&ArrayMmio` `!Send`).
#[derive(Clone, Copy)]
struct Regs;
impl Mmio for Regs {
    fn read32(&self, _: usize) -> u32 {
        0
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
    let hal = NopHal::<Regs, HostDma<[u8; 0]>>::new();
    let port = Port::new(Regs, Config::sbsa(None, None)).unwrap();
    let f = port.flush(&hal);
    assert_send(&f);
    std::println!("flush: {} bytes", size_of_val(&f));
    let irq = port.irq_handle();
    hw::testing::assert_send(&irq);
    hw::testing::assert_sync(&irq);
}
