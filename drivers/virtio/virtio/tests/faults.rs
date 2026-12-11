//! Fault injection: the device misbehaves and the driver reports it with
//! the right error, within its bounds, and recovers where it can.

mod common;

use common::*;
use virtio::blk::Request;
use virtio::ctrl::State;
use virtio::error::Wait;
use virtio::pci::Isr;
use virtio::ring::{AddError, BadRing as RingFault, Virtqueue};
use virtio::{Error, Transport};
use virtio_model::{Fault, ModelConfig};

#[test]
fn used_entry_with_bad_id_breaks_the_queue_until_reset() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 16);
    w.sim.with_device(|m, _| m.inject(Fault::UsedBadId));
    let r = w.exec(Request::Flush, &[]);
    assert_eq!(
        r,
        Err(Error::Device(virtio::error::Fault::QueueBroken(
            RingFault::IdOutOfRange(21)
        )))
    );
    assert_eq!(w.vq.fault(), Some(RingFault::IdOutOfRange(21)));
    // Adding to a broken queue is refused; polling yields nothing.
    let seg = hw::Segment::new(hw::BusAddr(0x1000), 1);
    assert!(matches!(
        w.vq.add(&w.sim, &[seg], &[], 9),
        Err(AddError::Broken(_))
    ));
    assert!(w.vq.poll_used(&w.sim).is_none());
    // Recovery: device reset, queue reset, set up again.
    w.sim.run(w.ctrl.reset(&w.sim)).unwrap();
    bring_up_again(&mut w);
    assert_eq!(w.exec(Request::Flush, &[]), Ok(1));
}

fn bring_up_again(w: &mut BlkWorld) {
    w.ctrl
        .negotiate(&w.sim, virtio::blk::wanted(w.ctrl.kind()))
        .unwrap();
    w.ctrl.features_ok(&w.sim).unwrap();
    w.vq.reset();
    assert_eq!(w.vq.fault(), None);
    setup(&w.sim, &mut w.ctrl, &w.vq).unwrap();
    go_live(&w.sim, &mut w.ctrl, &[0]);
}

#[test]
fn used_entry_not_a_head() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 16);
    w.sim.with_device(|m, _| m.inject(Fault::UsedNotAHead));
    let r = w.exec(Request::Flush, &[]);
    assert!(
        matches!(
            r,
            Err(Error::Device(virtio::error::Fault::QueueBroken(
                RingFault::NotAHead(_)
            )))
        ),
        "{r:?}"
    );
}

#[test]
fn len_lie_is_passed_through_for_the_caller_to_clamp() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 16);
    w.sim.with_device(|m, _| m.inject(Fault::UsedLenLie));
    // exec returns the device's len; a real consumer clamps it.
    assert_eq!(w.exec(Request::Flush, &[]), Ok(u32::MAX));
    assert_eq!(w.vq.free(), 16);
}

#[test]
fn dropped_kick_is_recovered_by_the_next_kick() {
    let mut cfg = ModelConfig::blk();
    let c = fast_config(&cfg);
    cfg.kick_policy = virtio_model::KickPolicy::Notify;
    let (sim, mut ctrl) = world_with(cfg, c);
    bring_up(&sim, &mut ctrl, virtio_model::Backend::Blk);
    let mut vq = split_queue(&sim, &ctrl, 0, 16);
    setup(&sim, &mut ctrl, &vq).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    sim.with_device(|m, _| m.inject(Fault::DropKick));
    let mut hdrs = sim.alloc(64, 64);
    let area = virtio::blk::ReqBuf { offset: 0 };
    let r = sim.run(virtio::blk::exec(
        &sim,
        &mut vq,
        &virtio::blk::Transfer::new(Request::Flush, &[]),
        &area,
        &mut hdrs,
        1u32,
        ctrl.timeouts(),
    ));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Request,
            ..
        })
    ));
    // With EVENT_IDX the device asked to be kicked when index 0 was passed;
    // that kick is gone and nothing new crosses the event, so (as in Linux)
    // further kicks are suppressed: a lost notification is fatal for the
    // queue, and the recovery is a reset.
    assert!(!vq.kick(&sim));
    let area2 = virtio::blk::ReqBuf {
        offset: virtio::blk::ReqBuf::LEN,
    };
    let (h, s) = area2.stage(&mut hdrs, &Request::Flush.header(0)).unwrap();
    vq.add(&sim, &[h], &[s], 2u32).unwrap();
    assert!(!vq.kick(&sim));
    assert_eq!(vq.free(), 12);
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.negotiate(&sim, virtio::blk::wanted(ctrl.kind()))
        .unwrap();
    ctrl.features_ok(&sim).unwrap();
    vq.reset();
    setup(&sim, &mut ctrl, &vq).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    let r = sim.run(virtio::blk::exec(
        &sim,
        &mut vq,
        &virtio::blk::Transfer::new(Request::Flush, &[]),
        &area,
        &mut hdrs,
        3u32,
        ctrl.timeouts(),
    ));
    assert_eq!(r, Ok(1));
}

#[test]
fn config_change_storm_and_needs_reset() {
    let w = BlkWorld::new(ModelConfig::blk(), 16);
    w.sim
        .with_device(|m, _| m.inject(Fault::ConfigChangeStorm(64)));
    assert_eq!(
        w.ctrl.read_config(|x| x.config_read32(8)),
        Err(Error::Device(virtio::error::Fault::ConfigUnstable))
    );
    // Single-field reads through the transport do not loop.
    let _ = w.ctrl.transport().config_read32(8);
    w.sim.with_device(|m, _| m.clear_faults());
    w.sim.with_device(|m, _| m.inject(Fault::NeedsReset));
    assert!(w.ctrl.needs_reset());
    assert!(w.ctrl.irq_handle().take_irq().0.is_set(Isr::CONFIG));
    assert!(
        w.sim
            .with_device(|m, _| m.status())
            .is_set(virtio::DeviceStatus::NEEDS_RESET)
    );
}

#[test]
fn device_vanishes_mid_flight() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 16);
    w.sim.with_device(|m, _| m.vanish());
    assert!(w.ctrl.transport().is_gone());
    let r = w.sim.run(w.ctrl.reset(&w.sim));
    assert_eq!(r, Err(Error::Gone));
    assert_eq!(w.ctrl.state(), State::Failed);
    // Data path keeps returning nothing rather than hanging.
    assert!(w.vq.poll_used(&w.sim).is_none());
}

#[test]
fn features_rejected_then_accepted_after_clearing() {
    let (sim, mut ctrl) = world(ModelConfig::net());
    sim.with_device(|m, _| m.inject(Fault::RejectFeaturesOk));
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.negotiate(&sim, virtio::net::wanted(ctrl.kind()))
        .unwrap();
    assert!(matches!(
        ctrl.features_ok(&sim),
        Err(Error::Device(virtio::error::Fault::FeaturesRejected { .. }))
    ));
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.negotiate(&sim, virtio::net::wanted(ctrl.kind()))
        .unwrap();
    assert!(ctrl.features_ok(&sim).is_ok());
}

#[test]
fn stuck_status_reset_times_out_in_bound() {
    let c = fast_config(&ModelConfig::net());
    let (sim, mut ctrl) = world_with(ModelConfig::net(), c);
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::StatusStuckOnReset));
    let t0 = sim.now();
    let r = sim.run(ctrl.reset(&sim));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::StatusClear,
            ..
        })
    ));
    let waited = sim.now() - t0;
    assert!(
        waited >= fast().reset.limit && waited < fast().reset.limit + ms(5),
        "{waited:?}"
    );
}
