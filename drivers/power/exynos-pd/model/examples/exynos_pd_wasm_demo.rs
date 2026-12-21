//! Display domain handoff and clock context restoration.
use exynos_pd::{Banks, Config, Controller, Domain, regs::CONTROLLER_OPTION};
use exynos_pd_model::{Firmware, Model, ModelConfig, banks};
use sim::{DMA_BASE, Sim};
fn main() {
    let id = Domain::Dpub;
    let mut model = Model::new(ModelConfig {
        on: 1 << id as u8,
        ..ModelConfig::default()
    });
    model.set(id.cmu(), CONTROLLER_OPTION, 0x100_0021);
    let h = Sim::new(model, DMA_BASE);
    let views = banks(&h, |u| id.uses(u));
    let b = Banks::new(&views).unwrap();
    let mut storage = [0; Domain::Dpub.words()];
    let mut c = Controller::new(Config::new(id), &mut storage).unwrap();
    let mut pmu = syscon::Direct::new(h.mmio(), 0x4000);
    let mut monitor = Firmware(&h);
    c.start(&b, &pmu, &h).unwrap();
    for on in [false, true] {
        h.run(c.set(&b, &mut pmu, &mut monitor, &h, on)).unwrap();
        let word = h.with_device(|d, _| d.word(id.cmu(), CONTROLLER_OPTION));
        println!("{id:?} {:?} option={word:#x}", c.state());
        assert_eq!(word, if on { 0x100_0021 } else { 0 });
    }
}
