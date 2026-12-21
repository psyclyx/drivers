//! Compile-time Send checks and 64-bit debug future sizes.
mod common;
use btfm_slim::{Controller, Interrupts, Variant};
use common::*;
use hw::{NopHal, testing::assert_send};

fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let cfg = config(Variant::Standard);
    let mut c = Controller::new(cfg).unwrap();
    let mut m = model(cfg);
    measure("start", c.start(&mut m, &NopHal));
    measure("open", c.open(&mut m, &NopHal, FM));
    measure("pause", c.pause(&mut m, &NopHal, FM.dai));
    measure("resume", c.resume(&mut m, &NopHal, FM.dai));
    measure("interrupts", c.interrupts(&mut m, &NopHal));
    measure(
        "acknowledge",
        c.acknowledge(&mut m, &NopHal, Interrupts::default()),
    );
    measure("suspend", c.suspend(&mut m, &NopHal));
    measure("wake", c.wake(&mut m, &NopHal));
    measure("close", c.close(&mut m, &NopHal, FM.dai));
    measure("stop", c.stop(&mut m, &NopHal));
}
