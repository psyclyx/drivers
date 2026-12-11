//! D5.4: the control futures are `Send` over an adapter that is, and their
//! sizes (recorded in the README).

use core::future::{Future, ready};

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{ArrayMmio, Diag, NopHal, Sleep};
use i2c::{Adapter, Addr, Client, ErrorKind, Func, I2c, Msg};
use i2c_hid::{Config, I2cHid, polled};

/// An adapter that completes every transfer at once.
struct Bus;
impl Adapter for Bus {
    type Error = ErrorKind;
    fn functionality(&self) -> Func {
        Func::I2C
    }
}
impl I2c for Bus {
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        _: &mut [Msg<'_>],
    ) -> impl Future<Output = Result<(), ErrorKind>> {
        ready(Ok(()))
    }
}

#[test]
fn control_futures_are_send() {
    let hal = NopHal::<ArrayMmio<1>, HostDma<[u8; 0]>>::new();
    let mut bus = Bus;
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
