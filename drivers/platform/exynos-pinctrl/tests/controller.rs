//! Bank geometry, pin isolation, IRQ delivery and register encoding.
use exynos_pinctrl::{Controller, Error, Group, Mode, SleepMode, Unsupported, regs, wire};
use exynos_pinctrl_model::PinModel;
use gpio::{Bias, Gpio, Trigger};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

#[test]
fn banks() {
    let mut total = 0;
    for group in Group::ALL {
        assert_eq!(Group::at(group.base()), Some(group));
        let mut filter = [[false; 4]; 19];
        for bank in 0..group.bank_count() {
            for bit in 0..8 {
                if let Ok(p) = group.pin(bank, bit) {
                    assert_eq!(group.named(p.name(), bit), Ok(p));
                    let (word, byte) = p.filter();
                    assert!(!filter[word][byte as usize]);
                    filter[word][byte as usize] = true;
                    total += 1;
                }
            }
            assert!(group.pin(bank, 8).is_err());
        }
        assert!(group.pin(group.bank_count(), 0).is_err());
    }
    assert_eq!(total, 206);
    assert_eq!(Group::Alive.named("gpa6", 2).unwrap().wake(), Some(22));
    assert_eq!(
        Group::CustomAlive.named("gpn0", 0).unwrap().wake(),
        Some(192)
    );
    assert_eq!(Group::Gsactrl.named("gps4", 3).unwrap().wake(), None);
    assert_eq!(Group::Peric0.named("gpp16", 3).unwrap().bank(), 17);
}
#[test]
fn reset_keep_and_restore() {
    let group = Group::Peric0;
    let s = Sim::new(PinModel::new(group), DMA_BASE);
    let mut ctrl = Controller::new(s.mmio(), group);
    let p = group.named("gpp1", 1).unwrap();
    let other = group.named("gpp1", 2).unwrap();
    let snap = ctrl.save(p).unwrap();
    ctrl.configure(p, Mode::Output(true), Bias::None, 3)
        .unwrap();
    ctrl.sleep(p, SleepMode::Keep, Bias::Down).unwrap();
    assert!(ctrl.get(p).unwrap());
    ctrl.set(p, false).unwrap();
    assert!(!ctrl.get(p).unwrap());
    ctrl.configure(other, Mode::Function(3), Bias::Up, 6)
        .unwrap();
    let adjacent = ctrl.save(other).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(regs::CON.at(1, 32)), 0x310);
        assert_eq!(d.reg(regs::DRV.at(1, 32)), 0x520);
        assert_eq!(d.reg(regs::CON_PDN.at(1, 32)), 12);
    });
    ctrl.restore(snap).unwrap();
    assert_eq!(ctrl.save(p).unwrap(), snap);
    assert_eq!(ctrl.save(other).unwrap(), adjacent);
    assert!(ctrl.set(p, true).is_err());
}
#[test]
fn bidirectional_gpio() {
    use gpio::Direction;
    let group = Group::Peric0;
    let s = Sim::new(PinModel::new(group), DMA_BASE);
    let mut c = Controller::new(s.mmio(), group);
    let p = group.pin(0, 1).unwrap();
    let other = group.pin(0, 2).unwrap();
    c.configure(p, Mode::Input, Bias::Up, 4).unwrap();
    c.configure(other, Mode::Function(4), Bias::Down, 1)
        .unwrap();
    let before = c.save(p).unwrap();
    let adjacent = c.save(other).unwrap();
    for level in [true, false] {
        c.set_direction(p, Some(level)).unwrap();
        s.with_device(|d, _| d.input(p, !level));
        assert_eq!(c.get(p), Ok(level));
        c.set_direction(p, None).unwrap();
        assert_eq!(c.get(p), Ok(!level));
        assert!(c.set(p, false).is_err());
    }
    s.with_device(|d, _| d.input(p, false));
    assert_eq!(c.save(p), Ok(before));
    assert!(c.set_direction(other, None).is_err());
    assert_eq!(c.save(other), Ok(adjacent));
    c.interrupt(p, Trigger::Rising, None).unwrap();
    assert!(c.set_direction(p, Some(true)).is_err());
}
#[test]
fn per_pin_irq() {
    let group = Group::Peric0;
    let s = Sim::new(PinModel::new(group), DMA_BASE);
    let mut ctrl = Controller::new(s.mmio(), group);
    let handle = ctrl.irq_handle();
    let a = group.pin(0, 4).unwrap();
    let b = group.pin(0, 0).unwrap();
    ctrl.interrupt(a, Trigger::Rising, Some(26)).unwrap();
    ctrl.interrupt(b, Trigger::Low, Some(28)).unwrap();
    s.with_device(|d, _| {
        d.input(a, true);
        assert_eq!(d.reg(regs::EFLTCON), 0x9c);
        assert_eq!(d.reg(regs::EFLTCON.at(1, 4)), 0x9a);
    });
    assert_eq!(handle.level(a), Ok(true));
    assert_eq!(handle.level(b), Ok(false));
    assert!(handle.level(Group::Alive.pin(0, 0).unwrap()).is_err());
    assert_eq!(handle.service(), Ok(Some(b)));
    assert!(handle.take_irq(b).unwrap());
    assert_eq!(handle.service(), Ok(Some(b)));
    ctrl.mask(b).unwrap();
    assert_eq!(handle.service(), Ok(Some(a)));
    assert!(handle.take_irq(a).unwrap());
    assert!(!handle.take_irq(a).unwrap());
    assert_eq!(handle.service(), Ok(None));
    assert!(!s.irq_asserted());
}
#[test]
fn full_eint_bank() {
    let group = Group::FarAlive;
    let s = Sim::new(PinModel::new(group), DMA_BASE);
    let mut ctrl = Controller::new(s.mmio(), group);
    let p = group.pin(0, 0).unwrap();
    assert!(ctrl.get(Group::Alive.pin(0, 0).unwrap()).is_err());
    assert_eq!(
        ctrl.sleep(p, SleepMode::High, Bias::Up),
        Err(Error::Unsupported(Unsupported::Sleep))
    );
    assert!(ctrl.interrupt(p, Trigger::Low, Some(64)).is_err());
    assert_eq!(s.records().len(), 0);
    for bit in 0..8 {
        ctrl.interrupt(group.pin(0, bit).unwrap(), Trigger::Both, Some(63))
            .unwrap();
    }
    s.with_device(|d, _| {
        assert_eq!(d.reg(regs::CON), u32::MAX);
        assert_eq!(d.reg(regs::EFLTCON), u32::MAX);
        d.input(p, true);
    });
    let snap = ctrl.save(p).unwrap();
    assert!(ctrl.take_irq(p).unwrap());
    ctrl.configure(p, Mode::Output(false), Bias::None, 2)
        .unwrap();
    ctrl.restore(snap).unwrap();
    assert_eq!(ctrl.save(p).unwrap(), snap);
    s.with_device(|d, _| d.vanish());
    assert_eq!(ctrl.get(p), Err(Error::Gone));
    assert_eq!(ctrl.irq_handle().level(p), Err(Error::Gone));
}
proptest! {
    #[test]
    fn fields(word in any::<u32>(),index in 0u8..8,value in 0u8..16){
        let updated=wire::nibble(word,index,value);
        for k in 0..8{
            prop_assert_eq!(updated>>(4*k)&15,if k==index{u32::from(value)}else{word>>(4*k)&15});
        }
        prop_assert_eq!(wire::service(word),((word>>3&31)as u8).checked_sub(1).map(|b|(b,(word&7)as u8)));
    }
}
