//! Share one bridge and deliver camera words to two consumers.
use csi2::{Lanes, Phy};
use qcom_ppi::{Config, Controller};
use qcom_ppi_model::{ModelConfig, PpiModel};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(PpiModel::new(ModelConfig::default()), DMA_BASE);
    let config = Config::new(Lanes::new(Phy::Cphy, &[2, 1]).unwrap());
    let mut bridge = Controller::new(s.mmio(), config).unwrap();
    s.run(bridge.start(&s)).unwrap();
    s.run(bridge.acquire(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.push(1, 16), 16));
    s.run(bridge.release(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.pop(1, 16), 16));
    s.run(bridge.stop(&s)).unwrap();
    println!("qcom-ppi shared source retained data until final release");
}
