//! Persistent GPIO level worker and surprise removal.
use gpio::{Bias, Level, Line};
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{Controller, Error, Mode, Pin, regs::TLMM};
use qcom_tlmm_model::TlmmModel;
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, active_low: bool, target: bool) -> Result<[Level; 2], Error> {
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(Faulty::new(s.mmio(), plan));
    let pin = Pin::new(1)?;
    let l = Line { pin, active_low };
    c.configure(pin, Mode::Input, Bias::None, 4)?;
    let high = active_low ^ target;
    s.with_device(|m, _| m.input(pin, !high));
    let ready = l.arm_level(&mut c, target)?;
    s.with_device(|m, _| m.input(pin, high));
    assert!(s.irq_asserted());
    assert_eq!(l.mask_level(&mut c)?, target);
    assert!(!s.irq_asserted());
    let held = l.arm_level(&mut c, target)?;
    assert!(!s.irq_asserted());
    let trace = s.records();
    assert_eq!(audit::fences(&trace, TLMM).count(), 0);
    assert_eq!(audit::sync(&trace, TLMM).count(), 0);
    Ok([ready, held])
}

#[test]
fn already_active_and_new_assertion() {
    for active_low in [false, true] {
        for target in [false, true] {
            let plan = Removal::after(u64::MAX);
            assert_eq!(
                run(&plan, active_low, target),
                Ok([Level::Armed, Level::Pending])
            );
            println!("level accesses {}", plan.accesses());
            for k in 0..=plan.accesses() {
                let cut = Removal::after(k);
                match run(&cut, active_low, target) {
                    Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
                    Ok(_) => assert_eq!(cut.lost_reads(), 0, "k={k}"),
                }
            }
        }
    }
}
