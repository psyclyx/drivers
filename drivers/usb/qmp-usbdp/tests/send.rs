//! Placement over Send platform handles.
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use qmp_usbdp::{Config, Controller, Level, Mode, Orientation, Rate, Route, Wake};

fn measured(name: &str, future: impl Future + Send) {
    assert_send(&future);
    println!("{name} {}", size_of_val(&future));
    drop(future);
}

#[test]
fn controls_are_send() {
    let mut c = Controller::new(ZeroMmio, Config::V3).unwrap();
    let mut set = async |_, _| true;
    let route = Route {
        mode: Mode::UsbDp,
        orientation: Orientation::Reverse,
    };
    measured("start", c.start(&NopHal, &mut set, route));
    measured("suspend", c.suspend(&NopHal, &mut set, Wake::SuperSpeed));
    measured("resume", c.resume(&NopHal, &mut set));
    measured("stop", c.stop(&NopHal, &mut set));
    measured(
        "start_dp",
        c.start_dp(&NopHal, &mut set, Rate::Rbr, &[Level::default(); 2]),
    );
    measured("stop_dp", c.stop_dp(&NopHal, &mut set));
    measured("release_removed", c.release_removed(&NopHal, &mut set));
}
