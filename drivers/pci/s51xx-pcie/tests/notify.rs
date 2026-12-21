//! PCI assignment, posted write integrity and MSI routing.
mod common;
use common::*;
use hw::{
    Bound, MsiMsg, PciConfig, PciId, PciKey,
    time::{ms, us},
};
use s51xx_pcie::{
    Config, Controller, Doorbell, Error, Fault, Invalid, Source, State, Unsupported, Wait,
};
use s51xx_pcie_model::{Fault as Inject, ModelConfig};

#[test]
fn reject_invalid_configuration_without_access() {
    let (s, _, _) = world();
    let mut cfg = ModelConfig::default().driver();
    let key = PciKey::new(PciId::new(0x1234, 0x1000));
    assert_eq!(Config::for_pci(key, cfg.doorbell), None);
    for n in [0, 1, 3, 32] {
        cfg.vectors = n;
        assert!(matches!(
            Controller::new(s.mmio(), cfg),
            Err(Error::Invalid(Invalid::Vectors))
        ));
    }
    cfg.vectors = 4;
    cfg.retries.command = 0;
    assert!(matches!(
        Controller::new(s.mmio(), cfg),
        Err(Error::Invalid(Invalid::Policy))
    ));
    assert_eq!(s.trace(), []);
}
#[test]
fn validate_before_repair() {
    let cfg = ModelConfig {
        command: 0,
        ..ModelConfig::default()
    };
    for (off, value, err) in [
        (0, 0x4444_5555, Unsupported::Function.into()),
        (0x10, 0, Fault::Bar.into()),
        (0x14, 0, Fault::Bar.into()),
        (0x40, 0x0188_0005, Unsupported::Msi.into()),
        (0x4c, 1, Unsupported::Msi.into()),
        (0x44, 1, Unsupported::Msi.into()),
    ] {
        let (s, mut d, c) = world_with(cfg);
        c.write32(off, value);
        assert_eq!(s.run(d.start(&s, &c)), Err(err));
        assert_eq!(c.read16(4), 0);
        check(&s, &[]);
    }
}
#[test]
fn nonzero_doorbell_at_last_dword() {
    let doorbell = Doorbell::new(0x2340_0000, 0x4000, 0x2340_3ffc).unwrap();
    let (s, mut d, c) = world_with(ModelConfig {
        doorbell,
        ..ModelConfig::default()
    });
    assert_eq!(doorbell.physical(0x1_1000_0000), Some(0x1_1000_3ffc));
    assert!(doorbell.matches(0x2340_0008, u32::MAX));
    assert!(!doorbell.matches(0x2340_0001, 0));
    assert_eq!(d.ring(&s, &c, 5), Err(Invalid::State.into()));
    s.run(d.start(&s, &c)).unwrap();
    d.ring(&s, &c, u16::MAX).unwrap();
    s.run(d.send(&s, &c, 0)).unwrap();
    check(&s, &[u16::MAX, 0]);
}
#[test]
fn command_retry_preserves_w1c_and_cancellation() {
    let (s, mut d, c) = world_with(ModelConfig {
        command: 0x400,
        ..ModelConfig::default()
    });
    let status = c.read16(6);
    inject(&s, Inject::Command(2));
    assert_eq!(s.run_within(us(1), d.start(&s, &c)), None);
    assert_eq!(d.state(), State::Starting);
    s.run(d.start(&s, &c)).unwrap();
    assert_eq!(c.read16(4), 0x406);
    assert_eq!(c.read16(6), status);
    c.write32(4, 2);
    assert_eq!(d.ring(&s, &c, 123), Err(Fault::Command(2).into()));
    inject(&s, Inject::Command(4));
    assert_eq!(s.run_within(us(1), d.send(&s, &c, 123)), None);
    assert_eq!(d.pending(), None);
    check(&s, &[]);
    s.run(d.send(&s, &c, 123)).unwrap();
    assert_eq!(c.read16(4), 6);
    assert_eq!(c.read16(6), status);
    check(&s, &[123]);
}
#[test]
fn disabled_reassignment_stays_disabled() {
    let (s, mut d, c) = active();
    c.write32(4, 0);
    c.write32(0x10, 0);
    assert_eq!(s.run(d.send(&s, &c, 3)), Err(Fault::Bar.into()));
    assert_eq!(c.read16(4), 0);
    check(&s, &[]);
}
#[test]
fn command_attempt_and_duration_limits() {
    let (s, mut d, c) = active();
    c.write32(4, 0);
    inject(&s, Inject::Command(10));
    assert_eq!(s.run(d.send(&s, &c, 1)), Err(Fault::Command(0).into()));
    let mut cfg = *d.config();
    cfg.timeouts.command = Bound::new(us(15), us(5));
    let mut d = Controller::new(s.mmio(), cfg).unwrap();
    inject(&s, Inject::Command(255));
    let result = s.run_within(ms(1), d.start(&s, &c)).unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        })
    ));
    check(&s, &[]);
}
#[test]
fn no_blind_replay() {
    let (s, mut d, c) = active();
    inject(&s, Inject::Ambiguous);
    assert_eq!(d.ring(&s, &c, 7), Err(Error::Gone));
    assert_eq!(d.pending(), Some((7, 1)));
    inject(&s, Inject::None);
    assert_eq!(s.run(d.send(&s, &c, 8)), Err(Invalid::Pending.into()));
    assert_eq!(d.save(&s, &c), Err(Invalid::Pending.into()));
    assert_eq!(d.reconcile(8), Err(Invalid::Pending.into()));
    d.reconcile(7).unwrap();
    d.ring(&s, &c, 8).unwrap();
    check(&s, &[7, 8]);
}
#[test]
fn confirmed_unaccepted_uses_bounded_retry() {
    let (s, old, c) = world();
    let mut cfg = *old.config();
    cfg.retries.doorbell = 2;
    let mut d = Controller::new(s.mmio(), cfg).unwrap();
    s.run(d.start(&s, &c)).unwrap();
    inject(&s, Inject::Reject);
    assert_eq!(d.ring(&s, &c, 17), Err(Error::Gone));
    assert_eq!(s.run_within(us(1), d.retry_unaccepted(&s, &c)), None);
    assert_eq!(d.pending(), Some((17, 1)));
    let before = s.now();
    assert_eq!(s.run(d.retry_unaccepted(&s, &c)), Err(Error::Gone));
    assert!(s.now().since(before) >= cfg.timeouts.doorbell);
    assert_eq!(d.pending(), Some((17, 2)));
    assert_eq!(
        s.run(d.retry_unaccepted(&s, &c)),
        Err(Fault::Exhausted.into())
    );
    d.reconcile(17).unwrap();
    assert_eq!(d.ring(&s, &c, 18), Err(Error::Gone));
    inject(&s, Inject::None);
    c.write32(4, 0);
    s.run(d.retry_unaccepted(&s, &c)).unwrap();
    assert_eq!(d.pending(), None);
    check(&s, &[18]);
}
#[test]
fn route_msi_and_honor_masks() {
    let (s, d, c) = active();
    let irq = d.irq_handle().unwrap();
    assert_eq!(irq.count(), 4);
    let first = irq.message(0).unwrap();
    for (index, source) in [
        (0, Source::Message),
        (1, Source::Status),
        (2, Source::Other(2)),
        (3, Source::Other(3)),
    ] {
        let m = s.with_device(|m, _| m.message(index)).unwrap();
        assert_eq!(Some(m), irq.message(index));
        let sample = irq.take_irq(m).unwrap();
        assert_eq!(sample.index(), index);
        assert_eq!(d.on_irq(sample), Ok(source));
    }
    assert_eq!(irq.message(4), None);
    for m in [
        MsiMsg {
            address: 0,
            ..first
        },
        MsiMsg {
            data: first.data + 4,
            ..first
        },
        MsiMsg {
            data: first.data - 1,
            ..first
        },
    ] {
        assert!(irq.take_irq(m).is_none());
    }
    c.write32(0x50, 2);
    assert_eq!(s.with_device(|m, _| m.message(1)), None);
    assert_eq!(s.with_device(|m, _| m.message(0)), Some(first));
}
