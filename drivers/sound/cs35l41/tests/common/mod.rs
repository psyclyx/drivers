//! Common register-level test world.
#![allow(dead_code)]
use cirrus_dsp::{Algorithm, Register, Space};
use cirrus_dsp_model::{
    Target,
    image::{Image, ROOT},
    mapped::Mapped,
};
use cs35l41::{Config, Controller, Timeouts, error::Vocab};
use cs35l41_model::{Amplifier, BOOST, ModelConfig};
use hw::{Bound, time::us};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) type World = Sim<Target<Amplifier>>;
pub(crate) type Port = Mapped<SimMmio<Target<Amplifier>>, Vocab>;
pub(crate) fn fast() -> Timeouts {
    let short = Bound::new(us(100), us(10));
    Timeouts {
        otp: short,
        mailbox: short,
        power_down: short,
        power_up: us(40),
        wake: short,
        wake_retry: short,
        power_manager: short,
        lock: short,
        ..Timeouts::LINUX
    }
}
pub(crate) fn config() -> Config {
    Config {
        timeouts: fast(),
        ..Config::new(BOOST)
    }
}
pub(crate) fn world_with(cfg: ModelConfig) -> (World, Port, Controller) {
    let s = Sim::new(Target::new(Amplifier::new(cfg)), DMA_BASE);
    let io = Mapped::new(s.mmio());
    (s, io, Controller::new(config()).unwrap())
}
pub(crate) fn world() -> (World, Port, Controller) {
    world_with(ModelConfig::default())
}
pub(crate) fn bring_up() -> (World, Port, Controller) {
    let (s, mut io, mut ctrl) = world();
    s.run(ctrl.start(&mut io, &s)).unwrap();
    s.run(ctrl.configure(&mut io, &s, cs35l41_model::STREAM))
        .unwrap();
    (s, io, ctrl)
}
pub(crate) fn reg(s: &World, r: Register) -> u32 {
    s.with_device(|d, _| d.device.reg(r))
}
pub(crate) fn image() -> Vec<u8> {
    let mut img = Image::new(ROOT, &[]);
    img.controls(ROOT.id, &[(Space::X, b"CAL", 2, 4)]);
    img.bytes()
}

/// Synthetic profile including legacy byte controls, user and shutdown events.
pub(crate) fn profile(bad_event: bool) -> Vec<u8> {
    use cs35l41::update::CSPL;
    let mut image = Image::new(Algorithm { id: CSPL, ..ROOT }, &[]);
    image.typed_controls(
        CSPL,
        &[(Space::Y, b"CSPL_UPDATE_PARAMS_CONFIG", 2, 32)],
        4,
        0,
    );
    image.controls(
        CSPL,
        &[
            (Space::X, b"CSPL_COMMAND", 3, 4),
            (Space::X, b"CSPL_STATE", 4, 4),
        ],
    );
    image.typed_controls(
        CSPL,
        &[(Space::X, b"NOTIFY", 5, 4)],
        cirrus_dsp::Control::ACKNOWLEDGED,
        7,
    );
    image.typed_controls(
        CSPL,
        &[(Space::Y, b"CLEANUP", 0, 4)],
        cirrus_dsp::Control::HOST_EVENT,
        0x8007,
    );
    image.typed_controls(
        CSPL,
        &[(Space::X, b"SHUTDOWN", 6, 4)],
        cirrus_dsp::Control::HOST_EVENT,
        if bad_event { 7 } else { 0x8007 },
    );
    image.bytes()
}
pub(crate) fn register(space: Space, offset: u32) -> Register {
    let base = match space {
        Space::X => ROOT.x,
        Space::Y => ROOT.y,
        _ => unreachable!(),
    };
    cirrus_dsp::Layout::Cs35l41
        .register(space, base + offset, 0, 4)
        .unwrap()
}
