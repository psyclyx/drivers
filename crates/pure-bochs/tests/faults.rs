//! Fault scenarios: a vanished device, a wrong interface version, VRAM that
//! disagrees with the BAR, a wedged device, scanouts outside VRAM.

#![allow(
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::assert_is_empty
)]

mod common;

use common::*;
use pure_bochs::{Error, Invalid, Unsupported};
use pure_bochs_model::{Fault, ModelConfig};
use pure_hw::Level;

#[test]
fn vanished_device_is_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(ctrl.probe(&sim), Err(Error::ControllerGone));
    assert!(ctrl.info().is_none());
}

#[test]
fn wrong_interface_id_is_refused() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::Id(0x1234)));
    assert_eq!(
        ctrl.probe(&sim),
        Err(Error::Unsupported(Unsupported::IdMismatch(0x1234)))
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(l, s)| *l == Level::Error && s == "bochs: ID mismatch (0x1234)")
    );
    // Any 0xB0Cx is accepted, as Linux masks with 0xfff0.
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::Id(0xb0c0)));
    assert_eq!(ctrl.probe(&sim).unwrap().id, 0xb0c0);
}

#[test]
fn vram_smaller_than_the_bar_wins() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    // 8 MiB reported behind a 16 MiB BAR.
    sim.with_device(|m, _| m.inject(Fault::Memory64k(128)));
    let info = ctrl.probe(&sim).unwrap();
    assert_eq!((info.vram, info.fb_size), (8 << 20, 8 << 20));
    assert!(
        sim.logs()
            .iter()
            .any(|(l, s)| *l == Level::Error && s.starts_with("bochs: size mismatch"))
    );
    // And modes are judged against it.
    assert_eq!(ctrl.mode_valid(4096, 1024), Ok(pure_bochs::ModeStatus::Mem));
}

#[test]
fn bar_smaller_than_vram_wins() {
    let cfg = ModelConfig::default();
    let c = config_for(&cfg).with_bars(4 << 20, MMIO_BAR);
    let (sim, mut ctrl) = world_with(cfg, c);
    assert_eq!(ctrl.probe(&sim).unwrap().fb_size, 4 << 20);
}

#[test]
fn wedged_device_is_visible_in_the_readback() {
    // Linux cannot tell; the readback can.
    let (sim, mut ctrl) = world(ModelConfig::default());
    ctrl.probe(&sim).unwrap();
    sim.with_device(|m, _| m.inject(Fault::IgnoreWrites));
    ctrl.set_mode(640, 480).unwrap();
    let st = ctrl.read_state();
    assert!(!st.enable.is_set(pure_bochs::regs::Enable::ENABLED));
    assert_eq!(st.xres, 0);
}

#[test]
fn scanouts_must_fit_vram() {
    let (sim, mut ctrl) = world(ModelConfig {
        vram: 4 << 20,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl, 1024, 768);
    let l = *ctrl.layout().unwrap();
    assert_eq!(l.pages(), 1);
    assert!(matches!(
        ctrl.flip(1),
        Err(Error::Invalid(Invalid::OutOfVram { .. }))
    ));
    sim.clear_trace();
    assert_eq!(
        ctrl.set_base(0, 0, 4100, 0),
        Err(Error::Invalid(Invalid::Pan {
            stride: 4100,
            addr: 0
        }))
    );
    assert!(sim.trace().is_empty(), "nothing written for a refused pan");
}
