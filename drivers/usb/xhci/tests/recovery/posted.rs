//! Posted writes can be the final access before the controller vanishes.

use super::{DeviceSpeed, Error, Harness, Irq, ModelConfig, Quirks};
use probe::fault::{DropWrites, Faulty, Plan, Removal};
use sim::{SimDma, SimMmio};
use xhci::{Fault, ring::EventRing, xfer::Interrupter};
use xhci_model::XhciModel;

fn pending() -> Harness {
    let mut h = Harness::new(ModelConfig::default(), Quirks::NONE, 2, 16);
    let s = h.sim.clone();
    s.run(h.bring_up()).unwrap();
    h.attach(1, DeviceSpeed::High);
    assert!(s.irq_asserted());
    h
}

fn control<P: Plan>(
    h: &Harness,
    plan: P,
) -> Interrupter<Faulty<SimMmio<XhciModel>, P>, SimDma<XhciModel>> {
    let s = &h.sim;
    Interrupter::new(
        h.ctrl.interrupter_window(Faulty::new(s.mmio(), plan), 0),
        EventRing::new(s.alloc(16 * 16, 64), 16).unwrap(),
        s.alloc(16, 64),
        Quirks::NONE,
    )
    .unwrap()
}

#[test]
fn removal_at_every_primary_irq_access() {
    for (auto, total) in [(true, 3), (false, 5)] {
        for at in 0..=total {
            let h = pending();
            let removal = Removal::after(at);
            let bar = Faulty::new(h.sim.mmio(), &removal);
            let handle = h.ctrl.irq_handle(&bar, auto);
            let result = handle.take_irq();
            if at == total {
                assert_eq!(result, Irq::Events);
                assert_eq!(removal.accesses(), total);
                assert_eq!(handle.take_irq(), Irq::Gone);
            } else {
                assert_eq!(result, Irq::Gone);
                assert_eq!(removal.lost_reads(), 1);
            }
        }
    }
}

#[test]
fn checked_delivery_keeps_an_unconsumed_event_pending() {
    let h = pending();
    let offset = h.ctrl.capabilities().rt_base() + 0x20;
    let blocked = control(&h, DropWrites { offset });
    assert_eq!(
        blocked.set_enabled(false),
        Err(Error::Device(Fault::Protocol))
    );
    assert!(h.sim.irq_asserted());
    h.intr.set_enabled(false).unwrap();
    assert!(!h.sim.irq_asserted());
    h.intr.set_enabled(true).unwrap();
    assert!(h.sim.irq_asserted());
    assert!(h.intr.peek_raw().is_some());
    for at in 0..3 {
        let removal = Removal::after(at);
        let masked = control(&h, &removal);
        assert_eq!(masked.set_enabled(false), Err(Error::Gone));
        assert_eq!(removal.lost_reads(), 1);
        h.intr.set_enabled(true).unwrap();
        assert!(h.sim.irq_asserted());
    }
}

#[test]
fn failed_ack_quarantines_the_consumer_until_reset() {
    for at in 0..=3 {
        let h = pending();
        let removal = Removal::after(at);
        let mut intr = control(&h, &removal);
        intr.begin();
        intr.finish();
        assert!(intr.removed());
        let stopped = removal.accesses();
        assert_eq!(intr.events(&h.sim).next(), None);
        assert_eq!(removal.accesses(), stopped);
        intr.reset();
        assert!(!intr.removed());
    }
}
