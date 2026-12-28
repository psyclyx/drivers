//! A board with a monitor and a driver bound to it.
#![allow(clippy::large_types_passed_by_value)]
#![allow(dead_code, unreachable_pub)]
use hw::{Window, time::ms};
use qcom_dp::{Config, Controller, Depth, Lanes, Link, Pin, Rate, Timeouts, Video};
use qcom_dp_model::{Board, Held, Map, Monitor, bind, display, link, resources};
use sim::{DMA_BASE, Sim};
pub type S = Sim<Board>;
pub type C = Controller<Map, Window<Map>>;
pub const BEST: Link = link(Rate::Hbr3, Lanes::Four);

/// Linux timing with fewer repetitions.
pub fn config(pin: Pin, flipped: bool) -> Config {
    Config {
        timeouts: Timeouts {
            attempts: 3,
            ddc: 3,
            trials: 30,
            trial: ms(1),
            ..Timeouts::LINUX
        },
        ..Config::canoe(pin, flipped)
    }
}
pub fn world(monitor: Monitor, cfg: Config) -> (S, C) {
    let s = Sim::new(Board::new(monitor), DMA_BASE);
    let c = bind(s.mmio(), cfg).unwrap();
    (s, c)
}
pub fn ready() -> (S, C) {
    let (s, mut c) = world(Monitor::new(BEST), config(Pin::C, false));
    s.go(c.start(&s, &mut resources(&s))).unwrap();
    s.go(c.probe(&s)).unwrap();
    (s, c)
}
pub fn video() -> Video {
    Video {
        mode: fb::Edid::new(&display()[..])
            .unwrap()
            .preferred_mode()
            .unwrap(),
        depth: Depth::Eight,
    }
}
pub fn clean(s: &S, c: &mut C) {
    s.go(c.stop(s, &mut resources(s))).unwrap();
    assert!(c.released());
    s.with_device(|b, _| {
        assert_eq!(b.held, Held::NONE);
        assert!(b.errors.is_empty(), "{:?}", b.errors);
    });
}

/// Every future ends within a minute of virtual time.
pub trait Bounded {
    fn go<F: Future>(&self, f: F) -> F::Output;
}
impl<D: sim::Device> Bounded for Sim<D> {
    fn go<F: Future>(&self, f: F) -> F::Output {
        self.run_within(core::time::Duration::from_secs(60), f)
            .expect("bounded")
    }
}
/// Everything was returned and no rule broken.
pub fn clean_board(b: &Board) {
    assert_eq!(b.held, Held::NONE);
    assert!(b.errors.is_empty(), "{:?}", b.errors);
}
