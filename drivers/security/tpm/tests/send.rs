//! D5.4: the control futures are `Send` when the caller's register type is
//! `Send + Sync`, and their sizes (recorded in the README).

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{Mmio, NopHal};
use tpm::crb::{Crb, CrbLayout, StartMethod};
use tpm::{Config, Controller, Tis};

/// A register window with no state: `Send + Sync`, unlike `ArrayMmio`
/// (whose `Cell`s make a future holding `&Tis<ArrayMmio>` `!Send`).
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
    let mut buf = [0u8; tpm::BUFSIZE];
    let mut tis = Controller::new(Tis::new(Regs), Config::LINUX).unwrap();
    let mut crb = Controller::new(
        Crb::new(
            Regs,
            CrbLayout::canonical(0xf80),
            StartMethod::CommandBuffer,
            false,
        ),
        Config::LINUX,
    )
    .unwrap();
    {
        let f = tis.init(&hal);
        assert_send(&f);
        std::println!("tis init: {} bytes", size_of_val(&f));
    }
    {
        let f = tis.identify(&hal, &mut buf);
        assert_send(&f);
        std::println!("tis identify: {} bytes", size_of_val(&f));
    }
    {
        let f = tis.transmit(&hal, &mut buf);
        assert_send(&f);
        std::println!("tis transmit: {} bytes", size_of_val(&f));
    }
    {
        let f = crb.transmit(&hal, &mut buf);
        assert_send(&f);
        std::println!("crb transmit: {} bytes", size_of_val(&f));
    }
    {
        let f = crb.auto_startup(&hal, &mut buf);
        assert_send(&f);
        std::println!("crb auto_startup: {} bytes", size_of_val(&f));
    }
}
