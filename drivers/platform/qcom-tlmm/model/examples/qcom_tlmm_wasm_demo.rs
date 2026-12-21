//! Touch IRQ on GPIO22.
use gpio::{Bias, Gpio, Trigger};
use qcom_tlmm::{Controller, Mode, Pin};
use qcom_tlmm_model::TlmmModel;
fn main() {
    let s = sim::Sim::new(TlmmModel::default(), sim::DMA_BASE);
    let mut c = Controller::new(s.mmio());
    let irq = Pin::new(22).unwrap();
    c.configure(irq, Mode::Input, Bias::Up, 2).unwrap();
    c.interrupt(irq, Trigger::Falling).unwrap();
    s.with_device(|d, _| {
        d.input(irq, true);
        d.input(irq, false);
    });
    assert!(s.irq_asserted());
    assert!(c.take_irq(irq).unwrap());
    assert!(!c.get(irq).unwrap());
    println!("GPIO22 falling edge");
}
