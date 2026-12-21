//! A latched pair of peripheral counters.
use hw::{Reg, Window};
use qcom_dcc::{Bus, Controller, Counters, List, Source};
use qcom_dcc_model::{Model, ModelConfig, RAM};
use sim::{DMA_BASE, Sim};

fn main() {
    let cfg = ModelConfig::default();
    let mut d = Model::new(cfg);
    d.counter(Bus::Ahb, 0x5000, 33);
    d.counter(Bus::Ahb, 0x5004, 45);
    let bank = Counters::new(Bus::Ahb, 0x5000, 8).unwrap();
    let reads = [bank.read(Reg::new(0), 2).unwrap()];
    let lists = [List::new(1, &reads).unwrap()];
    let s = Sim::new(d, DMA_BASE);
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), RAM), &lists, cfg.host()).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, cx| m.edge(false, cx.now()));
    let mut values = [0; 2];
    s.run(c.capture(&s, Source::Latched, &mut values)).unwrap();
    assert_eq!(values, [33, 45]);
    s.run(c.stop(&s)).unwrap();
    println!("DCC counter snapshot {values:?}");
}
