//! Deliver a logical trigger interrupt.
use coresight_tgu::{Controller, Limits, Program, Status};
use coresight_tgu_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut p = Program::new(Limits {
        steps: 2,
        conditions: 2,
        registers: 2,
        comparisons: 2,
        lines: 2,
    })
    .unwrap();
    p.compare(1, 17, 3).unwrap();
    let mut c = Controller::new(h.mmio(), &p);
    c.start(&h).unwrap();
    let irq = c.irq_handle(1).unwrap();
    let sample = Status {
        timer: 17,
        counter: 3,
        trigger: 1,
    };
    assert_eq!(h.with_device(|m, _| m.trigger(sample, 2)), 2);
    let event = c.on_irq(irq.take_irq().unwrap()).unwrap();
    assert_eq!(event, (1, sample));
    c.stop(&h).unwrap();
    println!("Trigger event {event:?}");
}
