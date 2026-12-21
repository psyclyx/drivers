//! Backlight over a simulated PMIC.
use qcom_wled::Controller;
use qcom_wled_model::{CONFIG, SINK, Sinks, bus};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let mut b = bus();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.brightness(&mut b, &s, 1280)).unwrap();
    assert_eq!(b.target::<Sinks>(SINK).unwrap().levels[0], 1280);
    println!("qcom-wled level {}", c.level());
    s.run(c.stop(&mut b, &s)).unwrap();
}
