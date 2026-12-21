//! Pin sharing, output, IRQ and mux behavior.
use gpio::{Bias, Gpio, Line, Trigger};
use proptest::prelude::*;
use qcom_tlmm::{Controller, Error, Mode, Pad, Pin, Unsupported, regs, wire};
use qcom_tlmm_model::TlmmModel;
use sim::{DMA_BASE, Sim};

#[test]
fn firmware_assignments() {
    assert_eq!(Pin::new(0).unwrap().mux("qup00"), Ok(2));
    assert_eq!(Pin::new(3).unwrap().mux("qup00"), Ok(1));
    assert_eq!(Pin::new(22).unwrap().mpm(), Some(21));
    assert_eq!(Pin::new(22).unwrap().wake(), Some((3, 1 << 12)));
    assert_eq!(
        Pin::new(45),
        Err(Error::Unsupported(Unsupported::Reserved(45)))
    );
    assert!(Pin::new(156).is_err());
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio());
    let p = Pin::new(0).unwrap();
    assert!(c.configure(p, Mode::Function("sd"), Bias::Up, 2).is_err());
    assert!(c.configure(p, Mode::Input, Bias::None, 9).is_err());
    assert_eq!(s.records().len(), 0);
    s.with_device(|d, _| {
        d.extended(p);
    });
    c.configure(p, Mode::Function("qup00"), Bias::Down, 8)
        .unwrap();
    s.with_device(|d, _| assert_eq!(d.reg(regs::GPIO_CFG), 0x18c9));
}
#[test]
fn storage_pads() {
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio());
    c.pad(Pad::SdClk, Bias::Down, Some(12)).unwrap();
    c.pad(Pad::SdCmd, Bias::Up, Some(8)).unwrap();
    c.pad(Pad::SdData, Bias::Up, Some(4)).unwrap();
    c.ufs_reset(true).unwrap();
    c.ufs_reset(false).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(regs::SDC2_CTL), 0x5f59);
        assert_eq!(d.reg(regs::UFS_RESET_IO), 1);
    });
}
#[test]
fn irq_ack_and_reassert() {
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio());
    let h = c.irq_handle();
    let p = Pin::new(22).unwrap();
    c.configure(p, Mode::Input, Bias::Up, 2).unwrap();
    c.interrupt(p, Trigger::Both).unwrap();
    assert_eq!(h.level(p), Ok(false));
    s.with_device(|d, _| {
        d.input(p, true);
    });
    assert!(s.irq_asserted());
    assert_eq!(h.level(p), Ok(true));
    assert!(s.irq_asserted());
    assert!(h.take_irq(p).unwrap());
    assert!(!s.irq_asserted());
    c.interrupt(p, Trigger::High).unwrap();
    assert!(h.take_irq(p).unwrap());
    assert!(s.irq_asserted());
    c.mask(p).unwrap();
    assert!(!s.irq_asserted());
}
#[test]
fn reset_and_restore() {
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio());
    let p = Pin::new(21).unwrap();
    let old = c.save(p).unwrap();
    c.configure(p, Mode::Output(true), Bias::None, 2).unwrap();
    let reset = Line {
        pin: p,
        active_low: true,
    };
    assert!(!reset.read(&c).unwrap());
    reset.write(&mut c, true).unwrap();
    assert!(!c.get(p).unwrap());
    c.restore(old).unwrap();
    assert_eq!(c.save(p).unwrap(), old);
}
proptest! {
    #[test]
    fn fields(old in any::<u32>(),strength in 0..8u32,mux in 0u8..10,oe in any::<bool>()){
        let word=wire::config(old,mux,Bias::Up,strength,oe);
        prop_assert_eq!(word>>2&15,u32::from(mux));
        prop_assert_eq!(word>>6&7,strength);
        prop_assert_eq!(word&512!=0,oe);
        prop_assert_eq!(word&0x2000,old&0x2000);
    }
}

#[test]
fn direction() {
    use gpio::Direction;
    use qcom_tlmm_model::{Injection, ModelConfig};
    let p = Pin::new(0).unwrap();
    let cfg = ModelConfig { extended: Some(p) };
    let s = Sim::new(TlmmModel::new(cfg), DMA_BASE);
    let mut c = Controller::new(s.mmio());
    c.configure(p, Mode::Function("qup00"), Bias::Up, 4)
        .unwrap();
    assert!(c.set_direction(p, None).is_err());
    c.configure(p, Mode::Input, Bias::Up, 4).unwrap();
    c.set_direction(p, Some(false)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.config(), cfg);
        d.inject(Injection::Input(p, true));
        assert_eq!(d.reg(regs::GPIO_CFG), 0x1a43);
    });
    assert_eq!(c.get(p), Ok(false));
    c.set_direction(p, None).unwrap();
    assert_eq!(c.get(p), Ok(true));
    s.with_device(|d, _| assert_eq!(d.reg(regs::GPIO_CFG), 0x1843));
}

// Linux drivers/misc/sim_detect.c and op_ant_detect.c use raw GPIO
// levels and a delayed confirmation of physical cable edges.
#[test]
fn presence_contacts() {
    use hw::time::ms;
    let sim = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut ctl = Controller::new(sim.mmio());
    let irqs = ctl.irq_handle();
    let slot = Line {
        pin: Pin::new(2).unwrap(),
        active_low: true,
    };
    let cable = Line {
        pin: Pin::new(3).unwrap(),
        active_low: false,
    };
    for line in [slot, cable] {
        ctl.configure(line.pin, Mode::Input, Bias::None, 2).unwrap();
    }
    assert!(slot.read(&ctl).unwrap());
    sim.with_device(|m, _| m.input(slot.pin, true));
    assert!(!slot.read(&ctl).unwrap());
    ctl.interrupt(cable.pin, Trigger::Both).unwrap();
    let mut debounce = gpio::Key::new(ms(500));
    debounce.commit(cable.read(&ctl).unwrap());
    let edge = |debounce: &mut gpio::Key, high| {
        sim.with_device(|m, _| m.input(cable.pin, high));
        assert!(irqs.take_irq(cable.pin).unwrap());
        assert_eq!(debounce.sample(sim.now(), cable.read(&ctl).unwrap()), None);
    };
    edge(&mut debounce, true);
    sim.advance(ms(15));
    edge(&mut debounce, false);
    assert_eq!(debounce.deadline(), None);
    for high in [true, false] {
        edge(&mut debounce, high);
        sim.advance(ms(499));
        assert_eq!(debounce.sample(sim.now(), cable.read(&ctl).unwrap()), None);
        sim.advance(ms(1));
        assert_eq!(
            debounce.sample(sim.now(), cable.read(&ctl).unwrap()),
            Some(high)
        );
        assert_eq!(debounce.pressed(), high);
    }
    ctl.mask(cable.pin).unwrap();
}

#[test]
fn checked_wake_validates_the_pin_before_access() {
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio());
    let unsupported = Pin::new(10).unwrap();
    assert_eq!(
        c.wake_enabled(unsupported),
        Err(Error::Unsupported(Unsupported::Wake))
    );
    assert_eq!(
        c.wake_checked(unsupported, true),
        Err(Error::Unsupported(Unsupported::Wake))
    );
    assert_eq!(s.records().len(), 0);
}
#[test]
fn checked_wake_preserves_neighbors_and_detects_lost_writes() {
    use qcom_tlmm::Fault;
    use qcom_tlmm_model::Injection;
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio());
    let pin = Pin::new(22).unwrap();
    let other = Pin::new(23).unwrap();
    assert_eq!(pin.wake().unwrap().0, other.wake().unwrap().0);
    c.wake(other, true).unwrap();
    for target in [true, false] {
        assert_eq!(c.wake_enabled(pin).unwrap(), !target);
        s.with_device(|m, _| m.inject(Injection::DropWake(pin)));
        assert_eq!(
            c.wake_checked(pin, target),
            Err(Error::Device(Fault::Wake(pin.number())))
        );
        assert_eq!(c.wake_enabled(pin).unwrap(), !target);
        assert!(c.wake_enabled(other).unwrap());
        c.wake_checked(pin, target).unwrap();
        assert_eq!(c.wake_enabled(pin).unwrap(), target);
        assert!(c.wake_enabled(other).unwrap());
    }
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.wake_enabled(pin), Err(Error::Gone));
    assert_eq!(c.wake_checked(pin, false), Err(Error::Gone));
}
