//! Shared scaffolding: firmware that set up a framebuffer, and the three
//! ways of binding it.
#![allow(dead_code, unreachable_pub)]

use pure_sim::{BusAddr, Sim};
use pure_simplefb::{Config, Controller, GopMode, MemRange, PlatformData, ScreenInfo};
use pure_simplefb_model::{FirmwareFb, ModelConfig};

pub type S = Sim<FirmwareFb>;

/// Firmware built from `cfg`, behind the simulator.
pub fn world(cfg: ModelConfig) -> S {
    world_with(cfg, &[])
}

/// Firmware built from `cfg` with `faults` injected.
pub fn world_with(cfg: ModelConfig, faults: &[pure_simplefb_model::Fault]) -> S {
    let mut fw = FirmwareFb::new(cfg);
    for f in faults {
        fw.inject(*f);
    }
    Sim::new(fw, BusAddr(0))
}

/// The `screen_info` the firmware left.
pub fn screen_info(sim: &S) -> ScreenInfo {
    ScreenInfo::read(&sim.with_device(|m, _| m.screen_info()))
}

/// The `screen_info` the EFI stub derives from the GOP mode.
pub fn gop_screen_info(sim: &S) -> Option<ScreenInfo> {
    let (info, base, size) = sim.with_device(|m, _| m.gop());
    GopMode::read(&info, base, size).screen_info()
}

/// Bind through the device-tree path.
pub fn bind_dt(sim: &S) -> pure_simplefb::Result<Controller> {
    let node = sim
        .with_device(|m, _| m.device_tree())
        .expect("binding names the format");
    let pd = PlatformData {
        width: node.width,
        height: node.height,
        stride: node.stride,
        format: node.format,
    };
    Controller::new(Config::for_platform_data(
        &pd,
        MemRange::new(node.reg.0, node.reg.1),
    )?)
}

/// Bind through `screen_info` (efidrm / vesadrm).
pub fn bind_si(sim: &S) -> pure_simplefb::Result<Controller> {
    Controller::new(Config::for_screen_info(&screen_info(sim))?)
}

/// Draw `f` into the firmware's framebuffer through `fb`.
pub fn draw<R>(sim: &S, fb: &Controller, f: impl FnOnce(&mut pure_fb::Surface<'_>) -> R) -> R {
    sim.with_device(|m, _| {
        let len = fb.map_range().len as usize;
        let mem = &mut m.memory_mut()[..len];
        let mut s = fb.surface(mem).expect("mapping holds the framebuffer");
        f(&mut s)
    })
}
