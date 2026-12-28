//! Every operation may move between threads.
mod common;
use btfm_swr::{Dai, Variant};
use common::*;
use hw::{NopHal, testing::assert_send};

fn measured(name: &str, fut: impl Future + Send) {
    assert_send(&fut);
    println!("{name} {}", size_of_val(&fut));
    drop(fut);
}
#[test]
fn futures_are_send() {
    let (_, mut b, mut c) = world(Variant::Ganges);
    let h = NopHal;
    let empty = schedule(&[]);
    measured("reset", c.reset(&mut b, &h, number(1)));
    measured("bind", c.bind(&mut b, &h, number(1)));
    measured("open", c.open(&mut b, &h, Dai::Playback, MONO, empty));
    measured("close", c.close(&mut b, &h, Dai::Playback, empty));
    measured("stop", c.stop(&mut b, &h, empty));
    println!("controller {}", size_of_val(&c));
}
