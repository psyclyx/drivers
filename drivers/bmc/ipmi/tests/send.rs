//! D5.4: the control futures are `Send` when the caller's register type is
//! `Send + Sync`, and their sizes (recorded in the README).

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{Mmio, NopHal};
use ipmi::{Config, Interface, Request};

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
    let mut kcs = Interface::kcs(Regs, Config::isa_kcs()).unwrap();
    let mut bt = Interface::bt(Regs, Config::isa_bt()).unwrap();
    let mut buf = [0u8; 64];
    {
        let f = kcs.identify(&hal);
        assert_send(&f);
        std::println!("kcs identify: {} bytes", size_of_val(&f));
    }
    {
        let f = kcs.command(&hal, &Request::GET_DEVICE_ID, &mut buf);
        assert_send(&f);
        std::println!("kcs command: {} bytes", size_of_val(&f));
    }
    {
        let f = bt.identify(&hal);
        assert_send(&f);
        std::println!("bt identify: {} bytes", size_of_val(&f));
    }
}
