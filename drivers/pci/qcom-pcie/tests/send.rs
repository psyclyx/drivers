//! Caller-owned future placement.
mod common;
use common::config;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use qcom_pcie::{Controller, LinkSpeed};
use qcom_pcie_model::windows;

fn measured(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    assert!(size_of_val(&f) < 4096);
    drop(f);
}
#[test]
fn control_futures_are_send() {
    let mut host = Controller::new(windows(ZeroMmio), config()).unwrap();
    let mut op = async |_| true;
    measured("start", host.start(&NopHal, &mut op));
    measured("stop", host.stop(&NopHal, &mut op));
    measured("recover", host.recover(&NopHal, &mut op));
    measured("release_removed", host.release_removed(&NopHal, &mut op));
    measured("block_l1", host.block_l1(&NopHal, 0));
    measured(
        "set_speed",
        host.set_speed(&NopHal, &mut op, LinkSpeed::Gt5),
    );
    measured("hand_over", host.hand_over(&NopHal, &mut op, true));
    measured("take_back", host.take_back(&NopHal, &mut op));
}
