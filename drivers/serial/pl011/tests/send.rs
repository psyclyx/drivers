//! D5.4: the control future is `Send` when the caller's register type is
//! `Send + Sync`, and its size (recorded in the README).

use hw::dma::HostDma;
use hw::testing::assert_send;
use pl011::{Config, Port};

#[test]
fn control_futures_are_send() {
    let hal = hw::testing::SendHal::<HostDma<[u8; 0]>>::new();
    let port = Port::new(hw::testing::ZeroMmio, Config::sbsa(None, None)).unwrap();
    let f = port.flush(&hal);
    assert_send(&f);
    std::println!("flush: {} bytes", size_of_val(&f));
    let irq = port.irq_handle();
    hw::testing::assert_send(&irq);
    hw::testing::assert_sync(&irq);
}
