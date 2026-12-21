//! Register ordering and surprise removal on every access boundary.
use gpio::{Bias, Direction, Gpio, Trigger};
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{Controller, Error, Mode, Pad, Pin, Settings, regs::TLMM};
use qcom_tlmm_model::TlmmModel;
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<TlmmModel>, Result<(), Error>) {
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut c = Controller::new(m);
        let p = Pin::new(22)?;
        let snap = c.save(p)?;
        c.configure(p, Mode::Input, Bias::Up, 4)?;
        c.interrupt(p, Trigger::Falling)?;
        let original = c.wake_enabled(p)?;
        c.wake_checked(p, true)?;
        s.with_device(|d, _| {
            d.input(p, true);
            d.input(p, false);
        });
        c.take_irq(p)?;
        c.configure(p, Mode::Output(true), Bias::None, 4)?;
        let change = Settings {
            mode: Some(Mode::Output(false)),
            drive_ma: Some(8),
            bias: None,
        };
        c.apply(p, change)?;
        assert!(c.matches(p, change)?);
        c.set(p, false)?;
        c.get(p)?;
        c.set_direction(p, None)?;
        c.set_direction(p, Some(true))?;
        c.restore(snap)?;
        c.wake_checked(p, original)?;
        let card = c.save_pad(Pad::SdClk)?;
        c.pad(Pad::SdClk, Bias::None, Some(12))?;
        c.ufs_reset(false)?;
        c.restore_pad(card)?;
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
    assert_eq!(audit::fences(&trace, TLMM).count(), 0);
    assert_eq!(audit::sync(&trace, TLMM).count(), 0);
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

#[test]
fn irq_routing_and_delivery_survive_lost_writes() {
    use probe::fault::DropWrites;
    use qcom_tlmm::regs::GPIO_INTR_CFG;
    for trigger in [Trigger::Falling, Trigger::Low] {
        let s = Sim::new(TlmmModel::default(), DMA_BASE);
        let pin = Pin::new(3).unwrap();
        let mut ctl = Controller::new(s.mmio());
        ctl.configure(pin, Mode::Input, Bias::Up, 2).unwrap();
        let mut lost = Controller::new(Faulty::new(
            s.mmio(),
            DropWrites {
                offset: GPIO_INTR_CFG.at(usize::from(pin.number()), 0x1000).offset,
            },
        ));
        assert!(matches!(
            lost.interrupt(pin, trigger),
            Err(Error::Device(_))
        ));
        ctl.interrupt(pin, trigger).unwrap();
        let armed = ctl.save(pin).unwrap();
        assert!(matches!(lost.mask(pin), Err(Error::Device(_))));
        s.with_device(|d, _| {
            d.input(pin, true);
            d.input(pin, false);
        });
        assert!(s.irq_asserted());
        ctl.mask(pin).unwrap();
        assert!(!s.irq_asserted());
        // For edge sensing the route and RAW_STATUS_EN already match.
        // Only the final forwarding write needs to change.
        assert!(matches!(
            lost.interrupt(pin, trigger),
            Err(Error::Device(_))
        ));
        assert!(matches!(lost.restore(armed), Err(Error::Device(_))));
        ctl.restore(armed).unwrap();
        assert_eq!(ctl.save(pin), Ok(armed));
    }
}
