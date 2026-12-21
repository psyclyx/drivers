//! Control future placement.
mod common;
use common::{GADGET, HOST, SLEEP, config};
use dwc3_msm::Controller;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};

fn measured(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}

#[test]
fn controls_are_send() {
    let mut dbm = dwc3_msm::dbm::Dbm::new(
        ZeroMmio,
        hw::Segment::new(hw::BusAddr(0x8000), 256),
        config().timeouts,
    )
    .unwrap();
    measured("reset_endpoint", dbm.reset_endpoint(&NopHal, 0));
    let mut c = Controller::new(ZeroMmio, config());
    let mut op = async |_| true;
    measured("start", c.start(&NopHal, &mut op, HOST));
    measured("suspend", c.suspend(&NopHal, &mut op, SLEEP));
    measured("resume", c.resume(&NopHal, &mut op));
    measured("switch", c.switch(&NopHal, &mut op, Some(GADGET)));
    measured("stop", c.stop(&NopHal, &mut op));
    measured("restart", c.restart(&NopHal, &mut op));
    measured("release_removed", c.release_removed(&NopHal, &mut op));
}
