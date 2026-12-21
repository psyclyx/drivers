//! Route and acknowledge an interrupt from a QPNP target.
use qcom_i2c_pmic::{Controller, Interrupts, Trigger};
use qcom_i2c_pmic_model::{CONFIG, DOMAIN, Fault, LINE, Pmic, bus};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = Controller::new(i2c_model::SimI2c::new(bus()), CONFIG).unwrap();
    let mut irq = Interrupts::new(DOMAIN).unwrap();
    s.run(irq.start(&mut b, &s)).unwrap();
    s.run(irq.configure(&mut b, &s, LINE, Trigger::Both, false))
        .unwrap();
    b.bus_mut()
        .bus
        .target_mut::<Pmic>(CONFIG.addresses[0])
        .unwrap()
        .inject(Fault::Levels {
            page: LINE.page,
            levels: 4,
        });
    let pending = s.run(irq.pending(&mut b, &s)).unwrap();
    assert_eq!(pending, [0, 4]);
    s.run(irq.ack(&mut b, &s, LINE)).unwrap();
    assert_eq!(s.run(irq.pending(&mut b, &s)).unwrap(), [0; 2]);
    s.run(irq.stop(&mut b, &s)).unwrap();
    println!("PMIC page masks {pending:?}");
}
