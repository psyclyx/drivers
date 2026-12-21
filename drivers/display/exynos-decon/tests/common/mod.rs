//! Display fixtures with short polling bounds.
#![allow(dead_code)]
use dsi_model::{CHANNEL, LINK};
use exynos_decon::{Config, Controller, Engine, Output, Source, Timeouts, Timing, Trigger, Window};
use exynos_decon_model::{Display, bind};
use gs_cm4::{Mode, Resolution, Scan, Te};
use hw::{Bound, time::us};
use sim::{DMA_BASE, Sim, SimMmio};

pub(crate) fn fast() -> Timeouts {
    let b = Bound::new(us(50), us(5));
    Timeouts {
        reset: b,
        frame: b,
        run: b,
        stop: b,
    }
}
pub(crate) fn config() -> Config {
    let timing = Timing::dsi(LINK, Output::Dsi0, Trigger::Video, 0).unwrap();
    Config {
        timeouts: fast(),
        ..Config::new(Engine::Primary, timing, 0x31)
    }
}
pub(crate) fn timing(resolution: Resolution) -> Timing {
    let link = Mode {
        resolution,
        scan: Scan::Variable(Te::Hz240),
    }
    .link(CHANNEL);
    Timing::dsi(link, Output::Dsi1, Trigger::Te1, 2).unwrap()
}
pub(crate) fn solid(t: Timing) -> Window {
    Window::new(0, Source::Color(0xff00_1122), t.bounds())
}
pub(crate) fn world(cfg: Config) -> (Sim<Display>, Controller<hw::Window<SimMmio<Display>>>) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), cfg).unwrap();
    c.configure(&s).unwrap();
    (s, c)
}
