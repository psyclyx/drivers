//! Snapshot a partial FIFO with signed current.
use qcom_qg::Controller;
use qcom_qg_model::{CONFIG, bus};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    s.run(c.start(&mut b, &s)).unwrap();
    let batch = s.run(c.snapshot(&mut b, &s)).unwrap();
    assert_eq!(batch.entries().len(), 3);
    assert_eq!(batch.tail().unwrap().0.current_ua, -305_176);
    println!("Net charge removed {} µA·ms", batch.discharge());
}
