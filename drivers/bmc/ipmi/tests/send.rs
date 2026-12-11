//! D5.4: the control futures are `Send` when the caller's register type is
//! `Send + Sync`, and their sizes (recorded in the README).

use hw::dma::HostDma;
use hw::testing::assert_send;
use ipmi::{Config, Interface, Request};

#[test]
fn control_futures_are_send() {
    let hal = hw::testing::SendHal::<HostDma<[u8; 0]>>::new();
    let mut kcs = Interface::kcs(hw::testing::ZeroMmio, Config::isa_kcs()).unwrap();
    let mut bt = Interface::bt(hw::testing::ZeroMmio, Config::isa_bt()).unwrap();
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
