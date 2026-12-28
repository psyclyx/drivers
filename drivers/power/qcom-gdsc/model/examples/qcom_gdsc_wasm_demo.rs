//! Power up, exercise hardware idle and collapse.
use qcom_gdsc::{Config, Controller, canoe};
use qcom_gdsc_model::{
    Model,
    canoe::{Bank, ModelConfig},
};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut domain = Controller::new(
        s.mmio(),
        Config {
            trigger: true,
            ..Config::DIRECT
        },
    )
    .unwrap();
    s.run(domain.start(&s)).unwrap();
    s.run(domain.acquire(&s)).unwrap();
    s.run(domain.hardware(&s, true)).unwrap();
    println!("{:?}", domain.status().unwrap());
    s.run(domain.release(&s)).unwrap();
    s.run(domain.stop(&s)).unwrap();

    // A PCIe domain of the second chip votes in a word it shares.
    let row = canoe::GCC[0];
    let s = Sim::new(Bank::new(&canoe::GCC, ModelConfig::default()), DMA_BASE);
    let mut domain = Controller::new(s.mmio(), row.config).unwrap();
    s.run(domain.start(&s)).unwrap();
    s.run(domain.acquire(&s)).unwrap();
    println!("{} {:?}", row.name, domain.status().unwrap());
    s.run(domain.release(&s)).unwrap();
    s.run(domain.stop(&s)).unwrap();
}
