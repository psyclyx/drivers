//! Suspendable futures.
mod common;
use common::ADDRESS;
use hw::{
    NopHal,
    testing::{PresetMmio, assert_send},
};
use qcom_geni::regs as r;
use wcd939x_usbss::{Cable, Config, Controller, Mode, Power};
fn measured(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn send_futures() {
    let mut c = Controller::new(Config::new(ADDRESS)).unwrap();
    let engine = PresetMmio(&[
        (r::GENI_FW_REVISION_RO.offset, 0x300),
        (r::SE_HW_PARAM_0.offset, 0x2010_0000),
        (r::SE_HW_PARAM_1.offset, 0x2010_0000),
    ]);
    let mut b = qcom_geni::Controller::new(
        engine,
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();
    let h = &NopHal;
    measured("start", c.start(&mut b, h));
    measured("attach", c.attach(&mut b, h, Cable::Headset));
    measured("detach", c.detach(&mut b, h, Cable::Headset));
    measured("swap_ground", c.swap_ground(&mut b, h, true));
    measured("audio_power", c.audio_power(&mut b, h, Power::Detect));
    measured("request", c.request(&mut b, h, Mode::Usb));
    measured("check", c.check(&mut b, h));
    measured("recover", c.recover(&mut b, h));
    measured("stop", c.stop(&mut b, h));
}
