//! Synthetic, noncontiguous slots sharing one slew word.
#![allow(dead_code)]
use hw::Window;
use lpass_lpi::{Config, Controller, Direction, Pad, Pull, Settings, Slew};
use lpass_lpi_model::{AUX, Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};
pub(super) const PADS: [Pad; 4] = [
    Pad {
        slot: 3,
        functions: 0b101,
        slew: Some(Slew::Auxiliary { word: 3, shift: 28 }),
    },
    Pad {
        slot: 0,
        functions: 0b11,
        slew: Some(Slew::Auxiliary { word: 3, shift: 30 }),
    },
    Pad {
        slot: 12,
        functions: 0b1011,
        slew: Some(Slew::Local(12)),
    },
    Pad {
        slot: 23,
        functions: 1,
        slew: None,
    },
];
pub(super) const GPIO: Settings = Settings {
    mux: 0,
    pull: Pull::Keeper,
    drive_ma: 8,
    direction: Direction::Output(true),
    slew: Some(2),
};
pub(super) type Pins = Controller<'static, Window<SimMmio<Model>>>;
pub(super) fn setup(cfg: ModelConfig) -> (Sim<Model>, Pins) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut ctl = Controller::new(
        Window::new(s.mmio(), 0),
        Some(Window::new(s.mmio(), AUX)),
        Config::new(&PADS),
    )
    .unwrap();
    ctl.start(&s).unwrap();
    (s, ctl)
}
