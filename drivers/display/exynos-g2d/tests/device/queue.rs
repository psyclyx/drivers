use super::{Device, setup};
use crate::common::{bring_up, cfg, job, layer, open, world};
use blit::{Address, Engine};
use exynos_g2d::{Family, Invalid, Priority, State};
use exynos_g2d_model::{Fault as Inject, Power};
use hw::time::us;

#[test]
fn all_slots_shared_source_and_priority_order() {
    let s = world();
    let mut c: Device<17, 16> = open(&s, s.mmio(), cfg(), 32).unwrap();
    let mut p = Power::default();
    s.run(bring_up(&s, &mut c, &mut p)).unwrap();
    let layers = [layer()];
    let mut live = Vec::new();
    for i in 0..16u8 {
        let mut f = job(i + 1, &layers);
        f.priority = Priority::from_raw(u32::from(i % 4)).unwrap();
        let ticket = c.submit(&s, &f).unwrap();
        assert_eq!(ticket.index(), usize::from(i));
        live.push(ticket);
    }
    assert_eq!(c.pending(), 65535);
    assert_eq!(c.buffers().busy(), 0x1_ffff);
    assert_eq!(c.submit(&s, &job(1, &layers)), Err(Invalid::Busy.into()));
    assert_eq!(s.run(c.reserve(&s, &mut p, &[])), Err(Invalid::Busy.into()));
    let status = c.status().unwrap();
    assert_eq!((status.running, status.queued), (1, 0xfffe));
    assert_eq!(s.run(c.wait(&s)).unwrap().mask(), 1);
    assert_eq!(c.buffers().busy(), 0x1_fffd);
    assert_eq!(
        c.buffers().write(Address::base(0), &[1]),
        Err(blit::Error::Busy)
    );
    s.advance(us(700));
    assert!(s.irq_asserted());
    let irq = c.irq_handle().take_irq().unwrap().unwrap();
    assert_eq!(irq.ids(), 0xfffe);
    let batch = c.on_irq(&s, irq).unwrap();
    assert_eq!(batch.tickets().collect::<Vec<_>>(), live[1..]);
    assert!(!s.irq_asserted());
    assert_eq!(c.buffers().busy(), 0);
    s.with_device(|m, _| {
        let order = m.frames().iter().map(|f| f.slot).collect::<Vec<_>>();
        assert_eq!(
            order,
            [0, 3, 7, 11, 15, 2, 6, 10, 14, 1, 5, 9, 13, 4, 8, 12]
        );
    });
    s.run(c.stop(&s, &mut p)).unwrap();
}

#[test]
fn stale_irq_and_stale_ticket_cannot_retire_reused_slot() {
    let (s, mut c, mut p) = setup::<2, 1>(Family::Zuma, 128);
    let layers = [layer()];
    let j = job(1, &layers);
    s.run(c.reserve(&s, &mut p, &[j])).unwrap();
    let handle = c.irq_handle();
    let old = c.submit(&s, &j).unwrap();
    assert!(handle.take_irq().unwrap().is_none());
    s.advance(us(41));
    let irq = handle.take_irq().unwrap().unwrap();
    assert_eq!(irq.status(), 0);
    assert_eq!(irq.ids(), 1);
    assert!(s.irq_asserted());
    let batch = c.on_irq(&s, irq).unwrap();
    assert!(batch.contains(old));
    assert_eq!(c.pending(), 0);
    let next = c.submit(&s, &j).unwrap();
    assert_eq!(next.index(), old.index());
    assert!(next.generation() > old.generation());
    assert!(!batch.contains(next));
    assert_eq!(c.on_irq(&s, irq).unwrap().mask(), 0);
    assert!(c.active(next));
    assert!(!c.active(old));
    assert!(s.run(c.wait(&s)).unwrap().contains(next));
}
#[test]
fn completion_between_snapshot_and_acknowledgment() {
    let (s, mut c, mut p) = setup::<3, 2>(Family::Gs101, 128);
    let layers = [layer()];
    s.run(c.reserve(&s, &mut p, &[job(1, &layers)])).unwrap();
    let first = c.submit(&s, &job(1, &layers)).unwrap();
    let second = c.submit(&s, &job(2, &layers)).unwrap();
    s.advance(us(45));
    let irq = c.irq_handle().take_irq().unwrap().unwrap();
    assert_eq!(irq.ids(), 1);
    s.advance(us(45));
    let done = c.on_irq(&s, irq).unwrap();
    assert!(done.contains(first) && done.contains(second));
    assert_eq!(done.mask(), 3);
    assert_eq!(c.poll(&s).unwrap().mask(), 0);
}
#[test]
fn muted_delivery_retains_the_hardware_latch() {
    let (s, mut c, mut p) = setup::<2, 1>(Family::Gs201, 128);
    let layers = [layer()];
    s.run(c.reserve(&s, &mut p, &[job(1, &layers)])).unwrap();
    s.with_device(|m, _| m.inject(Inject::Mute(true)));
    let live = c.submit(&s, &job(1, &layers)).unwrap();
    s.advance(us(60));
    assert!(!s.irq_asserted());
    assert!(c.irq_handle().take_irq().unwrap().is_some());
    assert!(c.poll(&s).unwrap().contains(live));
}

#[test]
fn preflight_rejects_busy_mappings_without_losing_readers() {
    let (s, mut c, mut p) = setup::<3, 2>(Family::Zuma, 128);
    let layers = [layer()];
    let frame = job(1, &layers);
    assert_eq!(c.submit(&s, &frame), Err(Invalid::Rate.into()));
    s.run(c.reserve(&s, &mut p, &[frame])).unwrap();
    assert_eq!(
        c.submit(&s, &job(0, &layers)),
        Err(Invalid::Buffer(blit::Error::Overlap).into())
    );
    assert_eq!(
        c.submit(&s, &job(3, &layers)),
        Err(Invalid::Buffer(blit::Error::Index).into())
    );
    let t = c.submit(&s, &frame).unwrap();
    assert_eq!(
        c.submit(&s, &frame),
        Err(Invalid::Buffer(blit::Error::Busy).into())
    );
    assert_eq!(
        c.buffers().read(Address::base(1), &mut [0]),
        Err(blit::Error::Busy)
    );
    assert_eq!(c.pending(), 1);
    assert_eq!(c.ticket(0), Some(t));
    assert_eq!(c.ticket(1), None);
    assert_eq!(c.state(), State::Running);
    let t2 = c.submit(&s, &job(2, &layers)).unwrap();
    assert!(s.run(c.wait(&s)).unwrap().contains(t));
    assert!(c.active(t2));
    assert_eq!(c.buffers().busy(), 5);
    assert!(s.run(c.wait(&s)).unwrap().contains(t2));
    assert_eq!(c.buffers().busy(), 0);
}
