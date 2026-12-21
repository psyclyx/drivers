//! Register ordering and surprise removal on every access boundary.
use exynos_pinctrl::{Controller, Error, Group, Mode, Settings, SleepMode, regs};
use exynos_pinctrl_model::PinModel;
use gpio::{Bias, Direction, Gpio, Trigger};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<PinModel>, Result<(), Error>) {
    let s = Sim::new(PinModel::new(Group::Peric0), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let group = Group::Peric0;
        let mut ctrl = Controller::new(m, group);
        let p = group.named("gpp1", 1)?;
        let saved = ctrl.save(p)?;
        ctrl.configure(p, Mode::Output(false), Bias::None, 2)?;
        ctrl.set(p, true)?;
        ctrl.set_direction(p, None)?;
        ctrl.set_direction(p, Some(false))?;
        ctrl.sleep(p, SleepMode::Low, Bias::Down)?;
        let change = Settings {
            mode: Some(Mode::Output(true)),
            bias: Some(Bias::Up),
            drive: Some(4),
            sleep: Some(SleepMode::Keep),
            sleep_bias: Some(Bias::None),
        };
        ctrl.apply(p, change)?;
        assert!(ctrl.matches(p, change)?);
        ctrl.get(p)?;
        ctrl.configure(p, Mode::Input, Bias::Up, 1)?;
        ctrl.interrupt(p, Trigger::Low, Some(0))?;
        ctrl.take_irq(p)?;
        ctrl.restore(saved)?;
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::PINCTRL).count(), 0);
    assert_eq!(audit::sync(&trace, regs::PINCTRL).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
