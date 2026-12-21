//! Compile-time Send checks and 64-bit debug future sizes.
mod common;
use common::*;
use hw::{NopHal, testing::assert_send};
use qm35::{Controller, Layer, client::Client, image::Image};
use qm35_model::Model;

fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let mut c = Controller::new(fast()).unwrap();
    let mut l = Model::default();
    let mut vote = async |_, _| true;
    measure("start", c.start(&mut l, &NopHal, &mut vote));
    let mut supplies = [qm35::power::Supply::new(regulator::FixedLevel(1), SUPPLIES, 1).unwrap()];
    measure(
        "start_with",
        c.start_with(&mut l, &NopHal, &mut supplies, &mut ()),
    );
    measure(
        "stop_with",
        c.stop_with(&mut l, &NopHal, &mut supplies, &mut ()),
    );
    measure("send", c.send(&mut l, &NopHal, Layer::Test, &[0]));
    measure("poll", c.poll(&mut l, &NopHal, &mut [0; 24]));
    measure("reset", c.reset(&mut l, &NopHal));
    let raw = two_stage(4096, 7056);
    let image = Image::parse(&raw).unwrap();
    measure("identify", c.identify(&mut l, &NopHal, &options()));
    measure("program", c.program(&mut l, &NopHal, &options(), image));
    let target = qm35::rom::Identity {
        revision: qm35::rom::Revision::C2,
        device: 0,
        soc: [0; 32],
        lifecycle: 5,
        uuid: [0; 16],
    };
    measure(
        "program_for",
        c.program_for(&mut l, &NopHal, &options(), image, &target),
    );
    let mut tx = [0; 32];
    let mut rx = [0; 32];
    let mut reply = [0; 32];
    let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
    let cmd = uci::Command::DeviceInfo.message(&mut []).unwrap();
    measure("begin", host.begin(&mut c, &mut l, &NopHal, cmd));
    measure("finish", host.finish(&mut c, &mut l, &NopHal, &mut |_| {}));
    measure("call", host.call(&mut c, &mut l, &NopHal, cmd, &mut |_| {}));
    measure(
        "call_retry",
        host.call_retry(&mut c, &mut l, &NopHal, cmd, 3, &mut |_| {}),
    );
    measure("pump", host.pump(&mut c, &mut l, &NopHal, &mut |_| {}));
    let mut flow = uci::session::Flow::new(8);
    flow.update(&uci::Notice::Session {
        token: 8,
        state: 2,
        reason: 1,
    })
    .unwrap();
    let mut data = [0; 48];
    let msg = uci::data::Data {
        token: 8,
        peer: 4,
        sequence: 1,
        bytes: &[0; 32],
    }
    .send(&mut data)
    .unwrap();
    let mut sender = host
        .sender(&mut flow, msg, qm35::client::DataOptions::AOSP)
        .unwrap();
    measure(
        "sender_step",
        sender.step(&mut c, &mut l, &NopHal, &mut |_| {}),
    );
    measure(
        "sender_finish",
        sender.finish(&mut c, &mut l, &NopHal, &mut |_| {}),
    );
    measure("stop", c.stop(&mut l, &NopHal, &mut vote));
}
