//! The audits CLAUDE.md asks of every driver, and why each is vacuous
//! here.
//!
//! `simplefb` has no registers and no DMA: it decodes what firmware left
//! (`screen_info`, a GOP mode, `simple-framebuffer` properties) and hands
//! back a geometry and a physical range for the caller to map. It takes no
//! `Mmio`, no `DmaBuffer` and no `Hal`, so there is no register block to
//! wrap in `probe::Faulty`, nothing to fence and nothing to sync.
//!
//! * Fences and syncs: the whole path (bind through `screen_info` and the
//!   device-tree path, map, draw a frame) leaves the trace empty, so
//!   `probe::audit::fences`/`sync` have nothing to judge. The test asserts
//!   the empty trace, so a future register or DMA access fails it and
//!   forces a real audit.
//! * Surprise removal: a clean run makes zero accesses, so the sweep has
//!   exactly one index, `k = 0`: the display gone before the driver runs.
//!   Binding from what firmware left before it went yields the same
//!   controller, and still makes no access (drawing into a vanished
//!   framebuffer is writes into the caller's mapping that go nowhere;
//!   Linux `simpledrm` cannot tell either).

mod common;

use common::*;
use fb::{Rect, Rgb, Rop};
use simplefb::{Config, Controller, MemRange, PlatformData};
use simplefb_model::ModelConfig;

/// Bind the firmware framebuffer both ways, as `efidrm` and `simpledrm`
/// would, and draw a frame through the first.
fn bring_up(sim: &S) -> (Controller, Controller) {
    let si = bind_si(sim).expect("efidrm binds");
    let dt = bind_dt(sim).expect("simpledrm binds");
    let g = *si.geometry();
    let px = Rgb::new(0x12, 0x34, 0x56).pack(g.format()).unwrap();
    draw(sim, &si, |s| {
        s.fill(Rect::new(0, 0, g.width(), g.height()), px, Rop::Copy);
    });
    (si, dt)
}

#[test]
fn bind_and_draw_make_no_device_access() {
    let sim = world(ModelConfig::default());
    bring_up(&sim);
    let t = sim.records();
    assert_eq!(
        t.len(),
        0,
        "simplefb touched the device; give it a regs map and a real fence/sync audit: {t:?}"
    );
}

#[test]
fn a_display_gone_before_bind_binds_from_what_firmware_left() {
    let sim = world(ModelConfig::default());
    let (clean_si, clean_dt) = bring_up(&sim);
    // What the boot path captured before the display went.
    let sim = world(ModelConfig::default());
    let si = screen_info(&sim);
    let node = sim.with_device(|m, _| m.device_tree()).expect("a DT node");
    sim.with_device(|m, _| m.vanish());
    let by_si = Controller::new(Config::for_screen_info(&si).unwrap()).unwrap();
    let pd = PlatformData {
        width: node.width,
        height: node.height,
        stride: node.stride,
        format: node.format,
    };
    let by_dt = Controller::new(
        Config::for_platform_data(&pd, MemRange::new(node.reg.0, node.reg.1)).unwrap(),
    )
    .unwrap();
    assert_eq!((by_si, by_dt), (clean_si, clean_dt));
    assert_eq!(sim.records().len(), 0);
}
