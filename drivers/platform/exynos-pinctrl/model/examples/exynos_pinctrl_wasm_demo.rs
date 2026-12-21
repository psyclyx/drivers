//! Power button interrupt.
use exynos_pinctrl::{Controller, Group};
use exynos_pinctrl_model::PinModel;
use gpio::{Gpio, Trigger};
fn main() {
    let g = Group::Alive;
    let sim = sim::Sim::new(PinModel::new(g), sim::DMA_BASE);
    let mut ctrl = Controller::new(sim.mmio(), g);
    let p = g.named("gpa4", 0).unwrap();
    sim.with_device(|d, _| d.input(p, true));
    ctrl.interrupt(p, Trigger::Both, Some(0)).unwrap();
    sim.with_device(|d, _| d.input(p, false));
    assert!(sim.irq_asserted() && ctrl.take_irq(p).unwrap());
    assert!(!ctrl.get(p).unwrap());
    println!("Power button pressed");
}
