//! The LPSS block has no futures (nothing waits); what crosses contexts
//! is the controller value and the suspend context, which are `Send` and
//! `Sync` over a `Send + Sync` register type.

use hw::NopHal;
use hw::testing::{ZeroMmio, assert_send, assert_sync};
use intel_lpss::{Board, Config, Controller, Quirks};

#[test]
fn values_are_send_and_sync() {
    let cfg = Config {
        info: Board::BxtI2c.info(),
        quirks: Quirks::NONE,
        bar_addr: 0,
    };
    let mut lpss = Controller::new(ZeroMmio, cfg).unwrap();
    assert_send(&lpss);
    assert_sync(&lpss);
    lpss.init(&NopHal::new()).unwrap();
    let saved = lpss.suspend(&NopHal::new()).unwrap();
    assert_send(&saved);
    std::println!(
        "Controller<ZeroMmio>: {} bytes, Saved: {} bytes",
        size_of_val(&lpss),
        size_of_val(&saved)
    );
}
