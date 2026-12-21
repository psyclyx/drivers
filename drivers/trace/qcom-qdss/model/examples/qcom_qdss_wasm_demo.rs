//! Generate counter edges, including a block split across writes.
use qcom_qdss::{Controller, Features};
use qcom_qdss_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Features::COUNT).unwrap();
    c.start(&s).unwrap();
    c.counter(&s, 4096).unwrap();
    assert_eq!(s.with_device(|d, _| d.produce(4095)), 0);
    let edges = s.with_device(|d, _| d.produce(8193));
    assert_eq!(edges, 3);
    c.stop(&s).unwrap();
    println!("QDSS issued {edges} byte counter edges");
}
