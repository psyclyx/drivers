//! D5.4: the control futures are `Send` when the caller's register type is
//! `Send + Sync`, and their sizes (recorded in the README).

use gic::{Config, Distributor, Firmware, Priorities, Redistributor};
use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{Mmio, NopHal};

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
    let cfg = Config::for_iidr(0x0000_043b, &Firmware::default(), false);
    // Zeroed registers are not a GICv3 distributor; build the values the
    // futures borrow from a redistributor (which attaches on any TYPER).
    assert!(Distributor::new(Regs, cfg).is_err());
    let rd = Redistributor::new(Regs, cfg).unwrap();
    let prio = Priorities::new(true, true);
    {
        let f = rd.wake(&hal);
        assert_send(&f);
        std::println!("rdist wake: {} bytes", size_of_val(&f));
    }
    {
        let f = rd.init(&hal, &prio);
        assert_send(&f);
        std::println!("rdist init: {} bytes", size_of_val(&f));
    }
    {
        let f = rd.mask(&hal, 27);
        assert_send(&f);
        std::println!("rdist mask: {} bytes", size_of_val(&f));
    }
}
