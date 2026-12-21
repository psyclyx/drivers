//! Command futures fit separately from the USB packet buffer.
mod common;
use aoc_usb::{Controller, Direction, wire::MAX_COMMAND};
use common::*;
use hw::{NopHal, testing::assert_send};

fn measured(name: &str, future: impl Future + Send) {
    assert_send(&future);
    println!("{name} {}", size_of_val(&future));
    drop(future);
}
#[test]
fn send_futures() {
    let (_, m) = world();
    let mut bytes = [0; MAX_COMMAND];
    let mut c = Controller::new(m, &mut bytes, config());
    measured("start", c.start(&NopHal, None));
    measured("connect", c.connect(&NopHal));
    measured("setup", c.setup(&NopHal, None));
    measured("notify", c.notify(&NopHal, DEVICE, true));
    measured("ring", c.ring(&NopHal, Direction::Capture, RING));
    measured("offload", c.offload(&NopHal, true));
    measured("stop", c.stop(&NopHal));
}
