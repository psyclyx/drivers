//! D5.4: the control futures are `Send` when the caller's register type is
//! `Send + Sync`, and their sizes (recorded in the README).

use hw::dma::HostDma;
use hw::testing::assert_send;
use tpm::crb::{Crb, CrbLayout, StartMethod};
use tpm::{Config, Controller, Tis};

#[test]
fn control_futures_are_send() {
    let hal = hw::testing::SendHal::<HostDma<[u8; 0]>>::new();
    let mut buf = [0u8; tpm::BUFSIZE];
    let mut tis = Controller::new(Tis::new(hw::testing::ZeroMmio), Config::LINUX).unwrap();
    let mut crb = Controller::new(
        Crb::new(
            hw::testing::ZeroMmio,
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
