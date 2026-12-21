//! Apply battery current limits and report asserted levels.
use qcom_bcl::Controller;
use qcom_bcl_model::{CONFIG, LIMITS, bus};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG);
    let mut b = bus();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.set_limits(&mut b, &s, LIMITS)).unwrap();
    let e = s.run(c.on_irq(&mut b, &s, 7)).unwrap();
    println!("battery levels {:#x}, {:?}", e.pending, e.sample);
    s.run(c.stop(&mut b, &s)).unwrap();
}
