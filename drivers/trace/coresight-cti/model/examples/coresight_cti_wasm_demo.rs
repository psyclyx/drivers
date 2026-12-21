//! Local trigger routing and matrix isolation.
use coresight_cti::{
    Controller,
    Direction::{Input, Output},
    Wiring,
};
use coresight_cti_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(
        s.mmio(),
        Wiring {
            inputs: 8,
            outputs: 4,
            filtered: 0,
            channels: 2,
        },
    );
    c.start(&s).unwrap();
    c.connect(&s, Output, 2, 1).unwrap();
    c.connect(&s, Input, 3, 1).unwrap();
    s.with_device(|m, _| m.triggers(8));
    assert_eq!(c.status().unwrap().outgoing, 2);
    c.gate(&s, 1, false).unwrap();
    let sample = c.status().unwrap();
    assert_eq!(sample.outputs, 4);
    assert_eq!(sample.outgoing, 0);
    s.with_device(|m, _| m.triggers(0));
    c.stop(&s).unwrap();
    println!("CTI delivered locally with the matrix gate closed");
}
