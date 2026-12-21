//! Execute one list per context and retire inline completions.
use cdm::{Builder, Command};
use qcom_cdm::{Arbitration, Config, Controller, Fifo};
use qcom_cdm_model::{CdmModel, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(CdmModel::new(ModelConfig::default()), DMA_BASE);
    let mut cfg = Config::new(Arbitration::RoundRobin, 64);
    cfg.depths = [4; 4];
    let arena = s.alloc(cfg.bytes().unwrap(), 64);
    s.with_device(|m, _| m.map(&arena));
    let mut c = Controller::new(s.mmio(), arena, cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    for f in Fifo::ALL {
        let mut words = [0; 4];
        let mut list = Builder::new(&mut words);
        list.extend(&[
            Command::Base(0x1000 * (f as u32 + 1)),
            Command::Random(&[[0x10, 42]]),
        ])
        .unwrap();
        c.submit(&s, f, list.finish()).unwrap();
    }
    s.run(c.drain(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.target(0x4010), Some(42)));
    s.run(c.stop(&s)).unwrap();
    println!("qcom-cdm retired one list in each of four contexts");
}
