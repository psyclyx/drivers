//! Future placement with no platform-specific storage.
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use qusb2::{Config, Controller, Inputs, Line, Role};

fn measured(name: &str, future: impl Future + Send) {
    assert_send(&future);
    println!("{name} {}", size_of_val(&future));
    drop(future);
}

#[test]
fn controls_are_send() {
    let mut c = Controller::new(ZeroMmio, Config::new(&[])).unwrap();
    let mut set = async |_, _| true;
    let i = Inputs::default();
    measured("start", c.start(&NopHal, &mut set, Role::Device, i));
    measured("suspend", c.suspend(&NopHal, &mut set, Line::Idle));
    measured("resume", c.resume(&NopHal, &mut set));
    measured("stop", c.stop(&NopHal, &mut set));
    measured("enable_dpdm", c.enable_dpdm(&NopHal, &mut set, i));
    measured("drive_dp_pulse", c.drive_dp_pulse(&NopHal, &mut set, i));
    measured("keep_eud", c.keep_eud(&NopHal, &mut set));
    measured("release_removed", c.release_removed(&NopHal, &mut set));
}
