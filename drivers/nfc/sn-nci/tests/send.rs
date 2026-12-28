//! Every operation may move between threads.
mod common;
use common::*;
use hw::{
    NopHal,
    testing::{PresetMmio, assert_send},
};
use nci::{Packet, Tag};
use qcom_geni as adapter;
use sn_nci::{Config, Controller, Io, Origin};
use sn_nci_model::{ModelConfig, Sn};

fn measured(name: &str, fut: impl Future + Send) {
    assert_send(&fut);
    println!("{name} {}", size_of_val(&fut));
    drop(fut);
}
#[test]
fn futures_are_send() {
    let cfg = adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
    let regs = PresetMmio(&[
        (adapter::regs::GENI_FW_REVISION_RO.offset, 0x300),
        (adapter::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
        (adapter::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
    ]);
    let mut bus = adapter::Controller::new(regs, cfg).unwrap();
    let mut pads = Sn::new(ModelConfig::SN220).pads();
    let mut scratch = [0; 258];
    let io = &mut Io {
        bus: &mut bus,
        gpio: &mut pads,
        hal: &NopHal,
        scratch: &mut scratch,
    };
    let mut c = Controller::new(Config::new(pins(true)));
    let packet = Packet {
        tag: Tag::Data(0),
        more: false,
        payload: &[],
    };
    measured("power_on", c.power_on(io));
    measured("power_off", c.power_off(io));
    measured("reset", c.reset(io));
    measured("identify", c.identify(io));
    measured("start", c.start(io));
    measured("send", c.send(io, packet));
    measured("receive", c.receive(io));
    measured("command", c.command(io, 0, &[], |_| {}));
    measured("write_raw", c.write_raw(io, &[0]));
    measured("read_raw", c.read_raw(io, &mut [0]));
    measured("element_on", c.element_on(io));
    measured("element_off", c.element_off(io));
    measured("element_reset", c.element_reset(io, Origin::Nfc, |_| {}));
    let on = c.element_protect(io, Origin::Nfc, true, |_| {});
    measured("element_protect", on);
    measured("enter_secure", c.enter_secure(io));
    println!("controller {}", size_of_val(&c));
}
