//! Fault injection: the device misbehaves and the driver reports it with
//! the right error, within Linux's time bounds, and recovers where Linux
//! does.

mod common;

use common::*;
use core::time::Duration;
use e1000e::ctrl::{LinkEvent, State};
use e1000e::error::Fault as DriverFault;
use e1000e::error::{SemaphoreKind, Wait};
use e1000e::regs::{self, Tctl};
use e1000e::tx::TxLimits;
use e1000e::{Error, Timeouts};
use e1000e_model::{Fault, ModelConfig};
use sim::{Instant, Level};

fn elapsed(sim: &S) -> Duration {
    sim.now().since(Instant::ZERO)
}

#[test]
fn mdic_never_ready_times_out_after_96ms() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::MdicNeverReady));
    let t0 = sim.now();
    let r = sim.run(ctrl.reset(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::MdicReady,
                ..
            })
        ),
        "{r:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
    let waited = sim.now().since(t0);
    // e1000e_read_phy_reg_mdic: 1920 iterations of 50 us.
    assert!(waited >= Timeouts::LINUX.mdic_ready.limit, "{waited:?}");
    assert!(
        waited < Timeouts::LINUX.mdic_ready.limit + ms(50),
        "{waited:?}"
    );
    // The fault was one-shot: a second reset succeeds.
    assert!(sim.run(ctrl.reset(&sim)).is_ok());
    assert_eq!(ctrl.state(), State::Reset);
}

#[test]
fn mdic_errors_are_reported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::MdicError));
    let r = sim.run(ctrl.read_phy(&sim, 1));
    assert!(
        matches!(r, Err(Error::Device(DriverFault::Mdi { reg: 1 }))),
        "{r:?}"
    );
    sim.with_device(|m, _| m.inject(Fault::MdicWrongRegister));
    let r = sim.run(ctrl.read_phy(&sim, 1));
    assert!(
        matches!(
            r,
            Err(Error::Device(DriverFault::MdicOffset { requested: 1, .. }))
        ),
        "{r:?}"
    );
    // The semaphore is released on both paths.
    sim.with_device(|m, _| {
        assert!(
            !regs::ExtcnfCtrl(m.reg(regs::EXTCNF_CTRL.offset)).is_set(regs::ExtcnfCtrl::SWFLAG)
        );
    });
    assert!(sim.run(ctrl.read_phy(&sim, 1)).is_ok());
}

#[test]
fn nvm_checksum_failure() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::BadChecksum));
    sim.run(ctrl.reset(&sim)).unwrap();
    let r = sim.run(ctrl.validate_nvm_checksum(&sim));
    assert!(
        matches!(r, Err(Error::Device(DriverFault::NvmChecksum { sum })) if sum != 0xBABA),
        "{r:?}"
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(l, s)| *l == Level::Error && s.contains("NVM Checksum Is Not Valid"))
    );
    // The MAC address is still readable (Linux continues with a warning).
    assert_eq!(sim.run(ctrl.read_mac_addr(&sim)).unwrap(), MAC);
}

#[test]
fn eerd_never_done() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::EerdNeverDone));
    let t0 = sim.now();
    let mut w = [0u16; 1];
    let r = sim.run(ctrl.read_nvm(&sim, 0, &mut w));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::EerdDone,
                ..
            })
        ),
        "{r:?}"
    );
    // e1000e_poll_eerd_eewr_done: E1000_NVM_POLL_READ iterations of 5 us.
    assert!(sim.now().since(t0) >= Timeouts::LINUX.eerd_done.limit);
    assert!(sim.run(ctrl.read_nvm(&sim, 0, &mut w)).is_ok());
}

#[test]
fn firmware_holding_mdio_blocks_the_phy_until_released() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::FirmwareHoldsMdio));
    let t0 = sim.now();
    let r = sim.run(ctrl.reset(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Device(DriverFault::SemaphoreBusy(
                SemaphoreKind::MdioOwnership
            )))
        ),
        "{r:?}"
    );
    // e1000_get_hw_semaphore_82574: 200 attempts, 100 us apart... Linux's
    // 82574 path actually polls SWFLAG for up to 20 ms.
    assert!(sim.now().since(t0) >= Timeouts::LINUX.mdio_ownership.limit);
    sim.with_device(|m, _| m.clear_faults());
    assert!(sim.run(ctrl.reset(&sim)).is_ok());
}

#[test]
fn auto_read_never_completes() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::AutoRdNeverDone));
    let r = sim.run(ctrl.reset(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::AutoReadDone,
                ..
            })
        ),
        "{r:?}"
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, s)| s.contains("Auto read by HW from NVM has not completed"))
    );
}

#[test]
fn master_requests_pending_is_not_fatal() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::MasterNeverDisables));
    sim.run(ctrl.reset(&sim))
        .expect("Linux only logs 'Master requests are pending'");
    assert!(
        sim.logs()
            .iter()
            .any(|(_, s)| s.contains("Master requests are pending"))
    );
}

#[test]
fn dropped_tdt_is_caught_with_verify_tail() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    tx.set_limits(TxLimits {
        verify_tail: true,
        ..tx.limits()
    });
    sim.with_device(|m, _| m.inject(Fault::DropNextTdt));
    let f = test_frame(100);
    let mut buf = sim.alloc(128, 64);
    sim::DmaBuffer::write_bytes(&mut buf, 0, &f);
    let seg = e1000e::tx::Segment::new(sim::DmaBuffer::bus_addr(&buf), 100);
    tx.enqueue(core::iter::once(seg), e1000e::tx::TxFlags::default())
        .unwrap();
    let r = tx.ring_doorbell(&sim);
    assert!(
        matches!(r, Err(Error::Device(DriverFault::DoorbellRejected))),
        "{r:?}"
    );
    // e1000e_update_tdt_wa: "the transmitter is disabled; schedule a reset".
    sim.with_device(|m, _| assert!(!Tctl(m.reg(regs::TCTL.offset)).is_set(Tctl::EN)));
    assert!(sim.with_device(|m, _| m.transmitted().is_empty()));
}

#[test]
fn dropped_tdt_without_verify_tail_goes_unnoticed() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::DropNextTdt));
    let f = test_frame(100);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    assert!(sim.with_device(|m, _| m.transmitted().is_empty()));
    assert!(tx.reclaim(&sim, &h).is_none());
    // A later kick republishes the tail and the frame goes out.
    tx.ring_doorbell(&sim).unwrap();
    assert_eq!(sim.with_device(|m, _| m.transmitted().len()), 1);
    assert!(tx.reclaim(&sim, &h).is_some());
}

#[test]
fn device_vanishes() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    let r = sim.run(ctrl.reset(&sim));
    assert!(matches!(r, Err(Error::Gone)), "{r:?}");
    assert_eq!(ctrl.state(), State::Failed);
    assert!(elapsed(&sim) < ms(1), "no waiting on a dead device");
}

#[test]
fn device_vanishes_after_bring_up() {
    let (sim, mut ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    // Everything reads all ones: the watchdog's PHY access fails fast or the
    // link check sees garbage; either way no panic and an error or no-change.
    let r = watchdog(&sim, &mut ctrl);
    assert!(r.is_err() || r == Ok(LinkEvent::NoChange), "{r:?}");
    let ev = take_irq(&mut ctrl);
    assert!(
        ev.asserted,
        "all-ones ICR looks asserted; the caller checks for 0xFFFFFFFF"
    );
    assert_eq!(ctrl.read_icr_raw().0, u32::MAX);
    tx.set_limits(TxLimits {
        verify_tail: true,
        ..tx.limits()
    });
    let f = test_frame(64);
    let (_b, _h) = transmit(&sim, &mut tx, &f);
    assert!(matches!(
        tx.ring_doorbell(&sim),
        Err(Error::Device(DriverFault::DoorbellRejected))
    ));
}

#[test]
fn hung_phy_is_detected_by_the_watchdog() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::PhyHung));
    // e1000_watchdog_task: "phy_hang_count > 1" over consecutive runs.
    let first = watchdog(&sim, &mut ctrl);
    assert_eq!(first, Ok(LinkEvent::NoChange));
    let second = watchdog(&sim, &mut ctrl);
    assert!(
        matches!(second, Err(Error::Device(DriverFault::PhyHung))),
        "{second:?}"
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, s)| s.contains("PHY appears hung"))
    );
    // A healthy PHY resets the count.
    sim.with_device(|m, _| m.clear_faults());
    assert_eq!(watchdog(&sim, &mut ctrl), Ok(LinkEvent::NoChange));
    sim.with_device(|m, _| m.inject(Fault::PhyHung));
    assert_eq!(watchdog(&sim, &mut ctrl), Ok(LinkEvent::NoChange));
}

#[test]
fn shortened_timeouts_are_honoured() {
    let mut config = config();
    config.timeouts.mdic_ready = config.timeouts.mdic_ready.with_limit(ms(2));
    let (sim, mut ctrl) = world_with(ModelConfig::default(), config);
    sim.with_device(|m, _| m.inject(Fault::MdicNeverReady));
    let t0 = sim.now();
    let r = sim.run(ctrl.reset(&sim));
    assert!(
        matches!(r, Err(Error::Timeout { timeout, .. }) if timeout.after == ms(2)),
        "{r:?}"
    );
    assert!(sim.now().since(t0) < ms(5));
}

#[test]
fn slow_mdic_and_eerd_still_complete() {
    let cfg = ModelConfig {
        mdic_latency: Duration::from_micros(40),
        eerd_latency: Duration::from_micros(4),
        reset_latency: ms(5),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
    let n_mdic = sim
        .trace()
        .iter()
        .filter(|a| matches!(a, sim::Access::Write { offset, .. } if *offset == regs::MDIC.offset))
        .count();
    assert!(n_mdic > 10, "{n_mdic} MDIC transactions");
}

#[test]
fn errors_display_with_context() {
    let e = Error::Timeout {
        waiting_for: Wait::MdicReady,
        timeout: hw::error::Timeout::new(ms(96)),
    };
    let s = format!("{e}");
    assert!(
        s.to_lowercase().contains("mdic") && s.contains("96ms"),
        "{s}"
    );
    assert!(format!("{}", Error::Gone).contains("not responding"));
    assert!(
        format!("{}", Error::Device(DriverFault::NvmChecksum { sum: 1 }))
            .to_lowercase()
            .contains("checksum")
    );
}
