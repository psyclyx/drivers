//! Caller-owned future placement.
mod common;
use common::{HOST, WAKE, config};
use dwc3_exynos::{Controller, Topology};
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
fn measure(label: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{label} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let mut c = Controller::new(ZeroMmio, config()).unwrap();
    let mut op = async |_| true;
    measure("start", c.start(&NopHal, &mut op, HOST));
    measure("switch", c.switch(&NopHal, &mut op, Some(HOST)));
    measure("ports", c.ports(&NopHal, &mut op, Topology::EMPTY));
    measure("restart_pipe", c.restart_pipe(&NopHal, &mut op));
    measure("connected", c.connected(&mut op, None));
    measure("suspend", c.suspend(&NopHal, &mut op, WAKE));
    measure("resume", c.resume(&NopHal, &mut op, false));
    measure("stop", c.stop(&NopHal, &mut op));
    measure("release_removed", c.release_removed(&NopHal, &mut op));
}
