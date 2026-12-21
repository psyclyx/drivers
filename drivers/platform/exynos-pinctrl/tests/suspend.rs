//! Power collapse, wake filtering, rollback and interrupt ownership.
use core::cell::Cell;
use exynos_pinctrl::{
    Controller, Error, Group, Invalid, Mode, Result, SleepMode, Unsupported, regs,
    suspend::{Image, Retention, State},
};
use exynos_pinctrl_model::{Injection, PinModel};
use gpio::{Bias, Trigger};
use hw::{Mmio, regmap::Width};
use probe::{Faulty, Plan, Removal, audit};
use sim::{DMA_BASE, Sim};

#[test]
fn geometry_and_power_loss() {
    for group in Group::ALL {
        let s = Sim::new(PinModel::new(group), DMA_BASE);
        let mut c = Controller::new(s.mmio(), group);
        let mut storage = vec![Image::default(); usize::from(group.bank_count())];
        if matches!(
            group,
            Group::Gsacore0 | Group::Gsacore1 | Group::Gsacore2 | Group::Gsacore3 | Group::Gsactrl
        ) {
            assert!(matches!(
                Retention::new(&mut c, &mut storage),
                Err(Error::Unsupported(Unsupported::Sleep))
            ));
            assert_eq!(s.records().len(), 0);
            continue;
        }
        let short = storage.len() - 1;
        assert!(matches!(
            Retention::new(&mut c, &mut storage[..short]),
            Err(Error::Invalid(Invalid::Storage))
        ));
        assert_eq!(s.records().len(), 0);
        let mut expected = vec![];
        for bank in 0..group.bank_count() {
            let width = group.pin(bank, 0).unwrap().bank_width();
            for bit in 0..width {
                let p = group.pin(bank, bit).unwrap();
                if group.has_sleep() {
                    c.sleep(p, SleepMode::Keep, Bias::Down).unwrap();
                }
                if group.has_sleep() && bit == 0 {
                    c.configure(p, Mode::Output(true), Bias::Up, 4).unwrap();
                } else {
                    c.configure(p, Mode::Input, Bias::Down, 6).unwrap();
                    c.interrupt(p, Trigger::Both, Some(63)).unwrap();
                    if bit == 2 {
                        c.mask(p).unwrap();
                    }
                }
                expected.push((p, c.save(p).unwrap()));
            }
        }
        let irq = group.pin(0, 0).unwrap();
        {
            let mut r = Retention::new(&mut c, &mut storage).unwrap();
            assert_eq!(r.resume(&s), Err(Error::Invalid(Invalid::State)));
            assert_eq!(r.pending([0; 3]), Err(Error::Invalid(Invalid::State)));
            r.suspend(&s).unwrap();
            assert_eq!(r.state(), State::Suspended);
            assert_eq!(r.suspend(&s), Err(Error::Invalid(Invalid::State)));
            s.with_device(|d, _| {
                for (p, _) in &expected {
                    if p.wake_bank() {
                        let (word, byte) = p.filter();
                        assert_eq!((d.reg(regs::EFLTCON.at(word, 4)) >> (8 * byte)) as u8, 0x80);
                    }
                }
                d.power_cycle();
                if group.has_sleep() {
                    assert_eq!(d.reg(regs::DAT), 0);
                }
                d.inject(Injection::Pending(irq));
            });
            r.resume(&s).unwrap();
            assert_eq!(r.state(), State::Running);
        }
        for (p, words) in expected {
            assert_eq!(c.save(p).unwrap(), words, "{p:?}");
        }
        s.with_device(|d, _| assert_eq!(d.reg(regs::EPEND), 1));
        let records = s.records();
        assert_eq!(audit::sync(&records, regs::PINCTRL).count(), 0);
        assert_eq!(audit::fences(&records, regs::PINCTRL).count(), 0);
    }
}

#[test]
fn partial_filter_word_and_crossing() {
    let g = Group::Alive;
    let s = Sim::new(PinModel::new(g), DMA_BASE);
    let mut c = Controller::new(s.mmio(), g);
    let mut storage = [Image::default(); 12];
    let reg = regs::EFLTCON.at(2, 4);
    s.mmio().write(reg, 0x13ac_feff);
    let mut r = Retention::new(&mut c, &mut storage).unwrap();
    r.suspend(&s).unwrap();
    assert_eq!(s.mmio().read(reg), 0x13ac_8080);
    s.with_device(|d, _| {
        for i in 0..8 {
            d.inject(Injection::Pending(g.named("gpa7", i).unwrap()));
        }
        d.inject(Injection::Pending(g.named("gpa11", 0).unwrap()));
    });
    assert_eq!(r.pending([0; 3]).unwrap(), [0xfc00_0000, 3, 0]);
    assert_eq!(r.pending([1 << 31, 1, 0]).unwrap(), [0x7c00_0000, 2, 0]);
    r.resume(&s).unwrap();
    assert_eq!(s.mmio().read(reg), 0x13ac_feff);
    s.with_device(|d, _| assert_eq!(d.reg(regs::EPEND.at(6, 4)), 255));
}

// Interrupt the first access to the second bank. The next attempt can read again.
#[derive(Default)]
struct Blackout(Cell<bool>, Cell<bool>);
impl Plan for Blackout {
    fn write(&self, _: u64, offset: usize, _: Width, value: u64) -> Option<u64> {
        if offset == regs::EFLTCON.offset && self.1.replace(false) {
            self.0.set(true);
        }
        Some(value)
    }
    fn read(&self, _: u64, offset: usize, _: Width, device: impl FnOnce() -> u64) -> u64 {
        if self.0.get()
            && [regs::EFLTCON.at(1, 4).offset, regs::DAT.at(1, 32).offset].contains(&offset)
        {
            u64::from(u32::MAX)
        } else {
            device()
        }
    }
}

#[test]
fn retry_uses_original_image() {
    let group = Group::Alive;
    let s = Sim::new(PinModel::new(group), DMA_BASE);
    let gone = Blackout::default();
    let mut c = Controller::new(Faulty::new(s.mmio(), &gone), group);
    let mut storage = [Image::default(); 12];
    s.mmio().write(regs::EFLTCON, 0xcccc_ffee);
    let mut r = Retention::new(&mut c, &mut storage).unwrap();
    r.suspend(&s).unwrap();
    gone.0.set(true);
    assert_eq!(r.resume(&s), Err(Error::Gone));
    assert_eq!(r.state(), State::Restoring);
    assert_eq!(r.suspend(&s), Err(Error::Invalid(Invalid::State)));
    gone.0.set(false);
    s.mmio().write(regs::EFLTCON, 0);
    r.resume(&s).unwrap();
    assert_eq!(s.mmio().read(regs::EFLTCON), 0xcccc_ffee);
    gone.1.set(true);
    assert_eq!(r.suspend(&s), Err(Error::Gone));
    assert_eq!(r.state(), State::Arming);
    assert_eq!(s.mmio().read(regs::EFLTCON), 0x8080_8080);
    gone.0.set(false);
    r.resume(&s).unwrap();
    assert_eq!(s.mmio().read(regs::EFLTCON), 0xcccc_ffee);
    gone.0.set(true);
    assert_eq!(r.suspend(&s), Err(Error::Gone));
    assert_eq!(r.state(), State::Running);
    assert_eq!(s.mmio().read(regs::EFLTCON), 0xcccc_ffee);
}

fn run(group: Group, removal: &Removal) -> Result<()> {
    let s = Sim::new(PinModel::new(group), DMA_BASE);
    let mut c = Controller::new(Faulty::new(s.mmio(), removal), group);
    let mut storage = [Image::default(); 18];
    let output = group.pin(0, 0)?;
    if group.has_sleep() {
        c.configure(output, Mode::Output(true), Bias::Up, 2)?;
    }
    let mut r = Retention::new(&mut c, &mut storage)?;
    r.suspend(&s)?;
    s.with_device(|d, _| d.power_cycle());
    r.pending([0; 3])?;
    if group.has_sleep() {
        r.resume_checked(&s, &[output])
    } else {
        r.resume(&s)
    }
}

#[test]
fn removal() {
    for group in [Group::Alive, Group::Hsi2] {
        let clean = Removal::after(u64::MAX);
        run(group, &clean).unwrap();
        println!("{group:?} {} accesses", clean.accesses());
        for i in 0..clean.accesses() {
            let fault = Removal::after(i);
            assert_eq!(run(group, &fault), Err(Error::Gone), "{group:?} {i}");
        }
    }
}

#[test]
fn restore_checks_before_unmask_and_retries() {
    use exynos_pinctrl::Fault;
    for reg in [
        regs::CON,
        regs::PUD,
        regs::DRV,
        regs::CON_PDN,
        regs::PUD_PDN,
        regs::DAT,
        regs::EFLTCON,
        regs::ECON,
    ] {
        let group = Group::Peric0;
        let h = Sim::new(PinModel::new(group), DMA_BASE);
        let mut ctrl = Controller::new(h.mmio(), group);
        let data = group.pin(0, 0).unwrap();
        let irq = group.pin(0, 1).unwrap();
        ctrl.configure(data, Mode::Output(true), Bias::Up, 4)
            .unwrap();
        ctrl.sleep(data, SleepMode::Keep, Bias::Down).unwrap();
        ctrl.interrupt(irq, Trigger::Rising, Some(7)).unwrap();
        let expected = [ctrl.save(data).unwrap(), ctrl.save(irq).unwrap()];
        let mut banks = [Image::default(); 18];
        {
            let mut pm = Retention::new(&mut ctrl, &mut banks).unwrap();
            pm.suspend(&h).unwrap();
            h.with_device(|d, _| {
                d.power_cycle();
                d.inject(Injection::Pending(irq));
                d.inject(Injection::Ignore(reg));
            });
            assert_eq!(pm.resume_checked(&h, &[irq]), Err(Invalid::State.into()));
            assert_eq!(pm.state(), State::Suspended);
            assert_eq!(
                pm.resume_checked(&h, &[data]),
                Err(Fault::Readback(reg.offset).into())
            );
            assert_eq!(pm.state(), State::Restoring);
            assert_eq!(h.mmio().read(regs::EMASK) & 2, 2);
            assert_eq!(h.mmio().read(regs::EPEND) & 2, 2);
            pm.resume_checked(&h, &[data]).unwrap();
            assert_eq!(pm.state(), State::Running);
        }
        assert_eq!(
            [ctrl.save(data).unwrap(), ctrl.save(irq).unwrap()],
            expected
        );
        assert!(ctrl.take_irq(irq).unwrap());
    }
}

#[test]
fn loss_of_mask_or_filter_does_not_arm_an_unverified_line() {
    use exynos_pinctrl::Fault;
    let group = Group::Alive;
    let pin = group.pin(0, 1).unwrap();
    let h = Sim::new(PinModel::new(group), DMA_BASE);
    let mut c = Controller::new(h.mmio(), group);
    c.interrupt(pin, Trigger::Both, Some(7)).unwrap();
    let initial = c.save(pin).unwrap();
    h.with_device(|d, _| d.inject(Injection::Ignore(regs::EMASK)));
    assert_eq!(
        c.interrupt(pin, Trigger::Falling, Some(4)),
        Err(Fault::Readback(regs::EMASK.offset).into())
    );
    assert_eq!(c.save(pin).unwrap(), initial);
    h.with_device(|d, _| d.inject(Injection::Ignore(regs::ECON)));
    assert_eq!(
        c.interrupt(pin, Trigger::Rising, Some(1)),
        Err(Fault::Readback(regs::ECON.offset).into())
    );
    assert_eq!(h.mmio().read(regs::EMASK) & 2, 2);
    c.restore(initial).unwrap();
    let mut images = [Image::default(); 18];
    {
        let mut pm = Retention::new(&mut c, &mut images).unwrap();
        h.with_device(|d, _| d.inject(Injection::Ignore(regs::EFLTCON)));
        assert_eq!(
            pm.suspend(&h),
            Err(Fault::Readback(regs::EFLTCON.offset).into())
        );
        assert_eq!(pm.state(), State::Arming);
        pm.resume(&h).unwrap();
    }
    assert_eq!(c.save(pin).unwrap(), initial);
}
