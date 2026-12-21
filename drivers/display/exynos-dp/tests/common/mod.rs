//! Display link fixture.
#![allow(dead_code, unreachable_pub)]
use dp::Lanes;
use dp::Link;
use dp::Rate;
use dp::alt::Pin;
use exynos_dp::{Audio, Config, Controller, Depth, Format, Playback, Sampling, Timeouts, Video};
use exynos_dp_model::{LinkModel, ModelConfig, display, resources};
use fb::Edid;
use hw::{Bound, BusAddr, Segment, time::us};
use sim::{DMA_BASE, Sim, SimMmio};
pub type S = Sim<LinkModel>;
pub type C = Controller<SimMmio<LinkModel>>;
pub const SOURCE: Link = Link {
    rate: Rate::Hbr3,
    lanes: Lanes::Four,
    enhanced: true,
    spread: true,
    fec: true,
};
pub fn fast() -> Timeouts {
    let b = Bound::new(us(60), us(10));
    Timeouts {
        reset: b,
        lock: b,
        longhop: b,
        aux: b,
        ..Timeouts::LINUX
    }
}
pub fn config() -> Config {
    Config {
        timeouts: fast(),
        ..Config::new(Pin::C, SOURCE)
    }
}
pub fn world_with(cfg: &Config, model: ModelConfig) -> (S, C) {
    let s = Sim::new(LinkModel::new(model), DMA_BASE);
    let c = Controller::new(s.mmio(), *cfg).unwrap();
    (s, c)
}
pub fn world() -> (S, C) {
    world_with(&config(), ModelConfig::default())
}
pub fn bring_up(s: &S, c: &mut C) {
    s.run(c.start(s, &mut resources(s))).unwrap();
}
pub fn train(s: &S, c: &mut C) {
    bring_up(s, c);
    s.run(c.probe(s)).unwrap();
    s.run(c.train(s, &mut resources(s))).unwrap();
}
pub fn mode() -> Video {
    Video::rgb(
        Edid::new(&display()[0][..])
            .unwrap()
            .preferred_mode()
            .unwrap(),
        Depth::Eight,
    )
}
pub fn stream(s: &S, c: &mut C) {
    train(s, c);
    s.run(c.video(s, mode(), None)).unwrap();
}
pub fn playback() -> Playback {
    Playback {
        audio: Audio::stereo(Sampling::Hz48000, Format::Packed16),
        fifo: BusAddr(0x80_8000),
        ring: dma::Cyclic {
            buffer: Segment::new(BusAddr(0x10_0000), 256),
            period: 64,
        },
    }
}
pub fn clean(s: &S, c: &mut C) {
    s.run(c.stop(s, &mut resources(s))).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.held(), (false, None));
        assert!(m.violations().is_empty(), "{:?}", m.violations());
    });
}
