//! Every control future can move between threads.
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use m31_eusb2::{Config, Controller, Reference, Role};

fn measured(name: &str, future: impl Future + Send) {
    assert_send(&future);
    println!("{name} {}", size_of_val(&future));
    drop(future);
}

#[test]
fn controls_are_send() {
    let mut phy = Controller::new(ZeroMmio, Config::new(Reference::Mhz19_2)).unwrap();
    let mut set = async |_, _| true;
    measured("start", phy.start(&NopHal, &mut set, Role::Device, false));
    measured("suspend", phy.suspend(&NopHal, &mut set));
    measured("resume", phy.resume(&NopHal, &mut set));
    measured("disconnect", phy.disconnect(&NopHal, &mut set, false));
    measured("stop", phy.stop(&NopHal, &mut set));
}
