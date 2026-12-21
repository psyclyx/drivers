//! Caller-owned future placement.
mod common;
use common::{DP, WAKE, config};
use dp::Drive;
use exynos_usbdrd::Controller;
use exynos_usbdrd_model::windows;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use usb_pd::typec::Orientation;
fn measured(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn controllers_are_send() {
    let mut p = Controller::new(windows(ZeroMmio), config()).unwrap();
    let mut set = async |_, _| true;
    let mut rails = exynos_usbdrd::hsi::Rails::new([1; 3]).unwrap();
    let mut supplies = [regulator::FixedLevel(1); 3];
    let mut notify = async |(): &mut (), _| Ok::<_, hw::Kind>(());
    measured(
        "rails.start",
        rails.start(&mut supplies, &mut (), &NopHal, &mut notify),
    );
    measured(
        "rails.stop",
        rails.stop(&mut supplies, &mut (), &NopHal, &mut notify),
    );
    measured("start", p.start(&NopHal, Orientation::Cc2, true, &mut set));
    measured("enable_pipe", p.enable_pipe(&NopHal, &mut set));
    measured("configure_dp", p.configure_dp(&NopHal, DP));
    measured("activate_dp", p.activate_dp(&NopHal));
    measured("drive", p.drive(&NopHal, [Drive::ZERO; 4]));
    measured("leave_dp", p.leave_dp(&NopHal));
    measured("suspend", p.suspend(&NopHal, WAKE));
    measured("resume", p.resume(&NopHal));
    measured("stop", p.stop(&NopHal, &mut set));
}
