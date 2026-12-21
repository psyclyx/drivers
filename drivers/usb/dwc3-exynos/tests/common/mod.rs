//! Shared simulated wrapper.
#![allow(dead_code, unreachable_pub)]
use dwc3_exynos::{Config, Controller, Flags as F, Role, Route, Timeouts, Usb, Wake};
use dwc3_exynos_model::{ExynosModel, ModelConfig, resources};
use hw::time::us;
use sim::{DMA_BASE, Sim, SimMmio};
use usb::wire::ch9::Speed;
use usb_pd::typec::Orientation;
pub type S = Sim<ExynosModel>;
pub type C = Controller<SimMmio<ExynosModel>>;
pub const HOST: Route = Route {
    orientation: Orientation::Cc1,
    usb: Some(Usb {
        role: Role::Host,
        maximum: Speed::Super,
    }),
    display: None,
};
pub const DEVICE: Route = Route {
    usb: Some(Usb {
        role: Role::Device,
        maximum: Speed::SuperPlus,
    }),
    ..HOST
};
pub const WAKE: Wake = Wake {
    hs: true,
    u3: Some(false),
};
pub fn fast() -> Timeouts {
    Timeouts { disconnect: us(70) }
}
pub fn config() -> Config {
    Config {
        flags: F::NO_VBUS_PAD
            | F::SPARSE
            | F::NO_EXTRA_DELAY
            | F::UX_EXIT_PX
            | F::ELASTIC
            | F::FORCE_GEN1
            | F::EXIT_RECOVERY
            | F::NO_FREECLK
            | F::USB3_LPM
            | F::NO_USB2_LPM
            | F::EXTRA_DELAY
            | F::PORT_CONTROL,
        host_timeout: 0x237,
        fladj: 27,
        timeouts: fast(),
    }
}
pub fn world_with(cfg: Config, model: ModelConfig) -> (S, C) {
    let s = Sim::new(ExynosModel::new(model), DMA_BASE);
    let c = Controller::new(s.mmio(), cfg).unwrap();
    (s, c)
}
pub fn world() -> (S, C) {
    world_with(config(), ModelConfig::default())
}
pub fn bring_up(s: &S, c: &mut C) {
    s.run(c.start(s, &mut resources(s), HOST)).unwrap();
}
pub fn clean(s: &S) {
    s.with_device(|m, _| {
        assert!(m.held().is_empty(), "{:?}", m.held());
        assert!(m.violations().is_empty(), "{:?}", m.violations());
        assert!(
            m.core().violations().is_empty(),
            "{:?}",
            m.core().violations()
        );
    });
}
pub fn reg(s: &S, offset: usize) -> u32 {
    s.with_device(|m, _| m.core().reg(offset))
}
