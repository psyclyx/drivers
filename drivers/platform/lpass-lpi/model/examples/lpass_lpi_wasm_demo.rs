//! Restore an LPASS audio pad after service restart.
use hw::Window;
use lpass_lpi::{Config, Controller, Direction, Pad, Pull, Settings, Slew};
use lpass_lpi_model::{AUX, Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let pads = [Pad {
        slot: 6,
        functions: 0b101,
        slew: Some(Slew::Auxiliary { word: 1, shift: 18 }),
    }];
    let mut c = Controller::new(
        Window::new(s.mmio(), 0),
        Some(Window::new(s.mmio(), AUX)),
        Config::new(&pads),
    )
    .unwrap();
    c.start(&s).unwrap();
    let boot = c.save(0).unwrap();
    let active = Settings {
        mux: 2,
        pull: Pull::Keeper,
        drive_ma: 6,
        direction: Direction::Input,
        slew: Some(2),
    };
    c.configure(0, active).unwrap();
    let snapshot = c.save(0).unwrap();
    c.offline(&s);
    s.with_device(|model, _| {
        model.power(false);
        model.power(true);
    });
    s.run(c.resume(&s, &[snapshot])).unwrap();
    assert_eq!(c.save(0).unwrap().settings(), active);
    println!("Restored {:?}", snapshot.settings());
    c.stop(&s, &[boot]).unwrap();
}
