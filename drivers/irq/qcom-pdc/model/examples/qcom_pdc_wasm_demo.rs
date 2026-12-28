//! A falling edge on a wake pin reaches the GIC, also after a deep sleep.
use qcom_pdc::{Config, Trigger, regs::VERSION_3_2};
use qcom_pdc_model::{Model, controller, pcie};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(VERSION_3_2), DMA_BASE);
    let mut c = controller(s.mmio());
    let pin = Config::SM8850.pin(61).unwrap();
    s.with_device(|d, _| d.drive(pin, true));
    c.start(&s).unwrap();
    let change = c.configure(pin, Trigger::Falling).unwrap();
    println!("pin 61 is INTID {}, {change:?}", pin.intid());
    c.enable(pin, true).unwrap();
    s.with_device(|d, _| d.forget());
    s.run_within(hw::time::s(1), c.restore(&s))
        .unwrap()
        .unwrap();
    s.with_device(|d, _| {
        d.pending.clear();
        d.drive(pin, false);
        println!("pending {:?}", d.pending);
        assert!(d.pending.contains(&pin.intid()));
    });
    pcie(s.mmio()).configure(103, Trigger::Low, true).unwrap();
}
