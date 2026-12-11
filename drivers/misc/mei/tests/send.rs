//! The control futures are `Send` when the caller's types are: built over
//! `ZeroMmio` and `NopHal` (never polled). Also prints their sizes for the
//! README.

mod common;

use common::*;
use hw::NopHal;
use hw::testing::{ZeroMmio, assert_send};
use mei::Inbound;
use mei::ctrl::Controller;
use mei_model::{ECHO_UUID, ModelConfig};

#[test]
fn control_futures_are_send() {
    // A connection value to build the per-connection futures with (it is
    // plain data; the futures are never polled).
    let (sim, mut real) = world(ModelConfig::default());
    bring_up(&sim, &mut real);
    let mut c = real.open(&ECHO_UUID).unwrap();

    let hal = NopHal::new();
    let mut ctrl: Controller<ZeroMmio, 32> = Controller::new(ZeroMmio, *real.config());
    let mut deliver = |_: Inbound<'_>| {};
    let mut buf = [0u8; 8];
    let sizes = [
        ("start", {
            let f = ctrl.start(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("reset", {
            let f = ctrl.reset(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("stop", {
            let f = ctrl.stop(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("connect", {
            let f = ctrl.connect(&hal, &mut c, &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("disconnect", {
            let f = ctrl.disconnect(&hal, &mut c, &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("send", {
            let f = ctrl.send(&hal, &mut c, b"x", &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("recv", {
            let f = ctrl.recv(&hal, &mut c, &mut buf, &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("d0i3_enter", {
            let f = ctrl.d0i3_enter(&hal, &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("d0i3_exit", {
            let f = ctrl.d0i3_exit(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 1024, "{name} future is {size} bytes");
    }
    eprintln!("Controller<_, 32>: {} bytes", size_of_val(&ctrl));
}
