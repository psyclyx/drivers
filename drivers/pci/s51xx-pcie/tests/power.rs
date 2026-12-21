//! Snapshot retention, D-state callbacks and failure policy.
mod common;
use common::*;
use hw::{Kind, PciConfig, pci::SaveError, time::us};
use s51xx_pcie::{Controller, DState, Error, Event, Fault, Invalid, Recovery, Restore, State};
use s51xx_pcie_model::Fault as Inject;

#[test]
fn both_snapshots_and_stale_irq() {
    let (s, mut d, c) = active();
    let irq = d.irq_handle().unwrap();
    let first = irq.message(0).unwrap();
    let sample = irq.take_irq(first).unwrap();
    let status = c.read16(6);
    let mut power = async |to| s.with_device(|m, _| m.power(to));
    for restore in [Restore::Runtime, Restore::Boot] {
        c.write32(4, 0x506);
        c.write32(0x4c, 0x80);
        c.write32(0x50, 4);
        s.run(d.suspend(&s, &c, &mut power)).unwrap();
        assert_eq!(s.with_device(|m, _| m.state()), DState::D3Hot);
        assert_eq!(c.read16(4), 0);
        assert_eq!(c.read32(0x10), 4);
        assert_eq!(d.irq_handle(), Err(Invalid::State.into()));
        assert_eq!(d.event(&s, Event::LinkDown), Recovery::Ignore);
        assert_eq!(d.ring(&s, &c, 4), Err(Invalid::State.into()));
        s.run(d.resume(&s, &c, restore, &mut power)).unwrap();
        assert_eq!(d.state(), State::Running);
        assert_eq!(d.on_irq(sample), Err(Invalid::Stale.into()));
        let current = d.irq_handle().unwrap().message(0).unwrap();
        assert_eq!(s.with_device(|m, _| m.message(0)), Some(current));
        assert_eq!(current.address, first.address);
        assert_eq!(c.read16(6), status);
        let expected = if restore == Restore::Boot {
            (0x406, first.data, 0)
        } else {
            (0x506, 0x80, 4)
        };
        assert_eq!((c.read16(4), current.data, c.read32(0x50)), expected);
        d.ring(&s, &c, 1).unwrap();
    }
    d.stop(&s, &c).unwrap();
    assert_eq!(c.read16(4) & 7, 0);
    check(&s, &[1, 1]);
}
#[test]
fn retry_from_incomplete_quiesce() {
    let (s, mut d, c) = active();
    inject(&s, Inject::Command(1));
    assert_eq!(
        d.save(&s, &c),
        Err(Fault::Config(SaveError::Readback(4)).into())
    );
    assert_eq!(d.state(), State::Saving);
    assert_eq!(d.irq_handle(), Err(Invalid::State.into()));
    assert_eq!(c.read16(0x42) & 1, 0);
    d.save(&s, &c).unwrap();
    d.restore(&s, &c, Restore::Runtime).unwrap();
    assert_eq!(c.read16(0x42) & 1, 1);
    assert!(s.with_device(|m, _| m.message(0)).is_some());
}
#[test]
fn restore_fault_keeps_mastering_off() {
    for (fault, off) in [(Inject::Bar, 0x10), (Inject::Address, 0x40)] {
        let (s, mut d, c) = active();
        let mut power = async |to| s.with_device(|m, _| m.power(to));
        s.run(d.suspend(&s, &c, &mut power)).unwrap();
        inject(&s, fault);
        assert_eq!(
            s.run(d.resume(&s, &c, Restore::Runtime, &mut power)),
            Err(Fault::Config(SaveError::Readback(off)).into())
        );
        assert_eq!(d.state(), State::Restoring);
        assert_eq!(c.read16(4) & 7, 0);
        assert_eq!(d.ring(&s, &c, 10), Err(Invalid::State.into()));
        inject(&s, Inject::None);
        d.restore(&s, &c, Restore::Runtime).unwrap();
        d.ring(&s, &c, 10).unwrap();
        check(&s, &[10]);
    }
}
#[test]
fn cancellable_power_and_removal() {
    let (s, mut d, c) = active();
    inject(&s, Inject::Power);
    let mut power = async |to| s.with_device(|m, _| m.power(to));
    assert_eq!(
        s.run(d.suspend(&s, &c, &mut power)),
        Err(Fault::Power(Kind::Device).into())
    );
    assert_eq!(d.state(), State::Saved);
    assert_eq!(
        s.run_within(
            us(1),
            d.suspend(&s, &c, &mut async |_| core::future::pending().await)
        ),
        None
    );
    inject(&s, Inject::None);
    s.run(d.suspend(&s, &c, &mut power)).unwrap();
    assert_eq!(
        s.run_within(
            us(1),
            d.resume(&s, &c, Restore::Runtime, &mut async |_| {
                core::future::pending().await
            })
        ),
        None
    );
    assert_eq!(d.state(), State::Suspended);
    s.with_device(|m, _| m.vanish());
    assert_eq!(
        s.run(d.resume(&s, &c, Restore::Runtime, &mut power)),
        Err(Error::Gone)
    );
    d.release_removed(&s);
    assert_eq!(d.state(), State::Stopped);
    check(&s, &[]);
}
#[test]
fn unsolicited_loss_preserves_uncertain_notification() {
    let (s, mut d, c) = active();
    inject(&s, Inject::Ambiguous);
    assert_eq!(d.ring(&s, &c, 8), Err(Error::Gone));
    assert_eq!(d.event(&s, Event::CompletionTimeout), Recovery::Retry);
    assert_eq!(d.ring(&s, &c, 8), Err(Fault::Link.into()));
    inject(&s, Inject::None);
    d.restore(&s, &c, Restore::Runtime).unwrap();
    assert_eq!(d.ring(&s, &c, 9), Err(Invalid::Pending.into()));
    d.reconcile(8).unwrap();
    d.ring(&s, &c, 9).unwrap();
    check(&s, &[8, 9]);
}
#[test]
fn outage_budgets_are_independent() {
    let (s, old, c) = world();
    let mut cfg = *old.config();
    cfg.retries.completion = 1;
    cfg.retries.link = 2;
    let mut d = Controller::new(s.mmio(), cfg).unwrap();
    for event in [
        Event::LinkDown,
        Event::CompletionTimeout,
        Event::RecoveryFailed,
    ] {
        s.run(d.start(&s, &c)).unwrap();
        for _ in 0..2 {
            for cause in [Event::LinkDown, Event::CompletionTimeout, Event::LinkDown] {
                assert_eq!(d.event(&s, cause), Recovery::Retry);
                d.restore(&s, &c, Restore::Runtime).unwrap();
            }
            d.save(&s, &c).unwrap();
            d.restore(&s, &c, Restore::Runtime).unwrap();
        }
        for cause in [Event::LinkDown, Event::CompletionTimeout, Event::LinkDown] {
            assert_eq!(d.event(&s, cause), Recovery::Retry);
        }
        assert_eq!(d.event(&s, event), Recovery::Isolate);
        assert_eq!(d.state(), State::Failed);
        assert_eq!(
            d.restore(&s, &c, Restore::Runtime),
            Err(Invalid::State.into())
        );
        d.release_removed(&s);
    }
    check(&s, &[]);
}
