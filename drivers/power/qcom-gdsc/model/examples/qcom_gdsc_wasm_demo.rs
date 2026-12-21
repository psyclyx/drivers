//! Power up, exercise hardware idle and collapse.
use qcom_gdsc::{Config, Controller};
use qcom_gdsc_model::Model;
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
}
