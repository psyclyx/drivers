//! Program and complete a pair of simultaneous flashes.
use qcom_flash::{Controller, Input, Mode, Request};
use qcom_flash_model::{CONFIG, Model, PAGE, bus};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    let requests = Request {
        ua: 1_200_000,
        mode: Mode::Flash(50),
    }
    .split(3)
    .unwrap();
    s.run(c.apply(&mut b, &s, requests, Input::Limit(1_250_000)))
        .unwrap();
    let m = b.target::<Model>(PAGE).unwrap();
    println!("flash currents {:?} µA", m.currents());
    m.elapse(50);
    let status = s.run(c.on_irq(&mut b, &s, 0)).unwrap();
    assert_eq!(status.expired, 3);
    assert_eq!(c.plan().total(), 0);
    s.run(c.stop(&mut b, &s)).unwrap();
}
