//! Enter the deepest idle state on the last online CPU.
use hw::time::us;
use qcom_lpm::{Controller, Limits, Request};
use qcom_lpm_model::{Model, fixture::config};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::<_, 4, 1>::new([Some(s.mmio())], config([15], 5)).unwrap();
    c.start(&s).unwrap();
    for (cpu, t) in [(2, 3000), (0, 7000)] {
        let mut limits = Limits::ANY;
        limits.wake = Some(s.now().saturating_add(us(t)));
        c.begin(&s, &(), &(), Request::idle(cpu, limits)).unwrap();
        let call = c.commit(&s, cpu, &(), &mut (), 0).unwrap();
        println!("CPU {cpu} {call:?}");
    }
    s.advance(us(3000));
    assert!(s.irq_asserted());
    for cpu in [0, 2] {
        c.exit(&s, cpu, &mut ()).unwrap();
    }
    c.stop(&s).unwrap();
    s.with_device(|d, _| assert_eq!(d.errors, 0));
}
