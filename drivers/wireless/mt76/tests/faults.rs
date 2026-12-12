//! Device-level faults from the model and the recovery Linux would run:
//! each fails the step it should with the error Linux reports, sends the
//! caller the right [`Escalation`], and the recovery brings the chip back.

mod common;

use core::time::Duration;

use common::*;
use hw::Kind;
use mt76::ctrl::{Escalation, Firmware, State};
use mt76::regs;
use mt76::wire::coredump::Coredump;
use mt76::wire::mcu::{Cmd, sem};
use mt76::{Error, Fault, Inbound, Invalid, Wait};
use mt76_model::{Fault as Inject, ModelConfig};
use probe::query;

fn faulty(f: Inject) -> World {
    let w = world(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(f));
    w
}

fn start(w: &mut World) -> mt76::Result<()> {
    let fw = Firmware {
        patch: &w.fw.0,
        ram: &w.fw.1,
    };
    w.sim.run(w.ctrl.start(&w.sim, &mut w.tx, &mut w.rx, &fw))
}

fn waited(e: &Error) -> Option<Wait> {
    match e {
        Error::Timeout { waiting_for, .. } => Some(*waiting_for),
        _ => None,
    }
}

#[test]
fn ownership_never_syncs() {
    let mut w = faulty(Inject::OwnStuck);
    let e = start(&mut w).unwrap_err();
    assert_eq!(e, Error::Device(Fault::Ownership));
    assert_eq!(w.ctrl.state(), State::Failed);
    assert_eq!(w.ctrl.escalation(&e), Escalation::Reset);
    // HOST_SET_OWN once (the firmware owns it already), then
    // MT792x_DRV_OWN_RETRY_COUNT tries of HOST_CLR_OWN.
    let t = w.sim.trace();
    assert_eq!(query::count_writes(&t, regs::MT_CONN_ON_LPCTL.offset), 11);
}

#[test]
fn subsystem_reset_never_finishes() {
    let mut w = faulty(Inject::WfsysStuck);
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::WfsysInit));
}

#[test]
fn dma_never_idles() {
    let mut w = faulty(Inject::DmaBusy);
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::DmaIdle));
    assert_eq!(w.ctrl.state(), State::Failed);
}

#[test]
fn a_silent_firmware_times_out_and_asks_for_a_reset() {
    let mut w = faulty(Inject::Silent);
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::Response(Cmd::PATCH_SEM_CONTROL)));
    assert_eq!(w.ctrl.escalation(&e), Escalation::Reset);
    assert_eq!(w.ctrl.pending(), None);
}

#[test]
fn a_timed_out_command_is_resent_with_its_sequence() {
    let mut cfg = config_for(&ModelConfig::default());
    cfg.retries.mcu = 1;
    let mut w = world_with(ModelConfig::default(), &cfg);
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.inject(Inject::Silent));
    let e = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |_| {}))
        .unwrap_err();
    assert_eq!(waited(&e), Some(Wait::Response(Cmd::THERMAL_CTRL)));
    let log = w.sim.with_device(|m, _| m.log().clone());
    let sent: Vec<_> = log.commands.iter().filter(|c| c.0 == 0xed).collect();
    assert_eq!(sent.len(), 2);
    assert_eq!(sent[0].2, sent[1].2, "the resend keeps its sequence");
}

#[test]
fn a_busy_semaphore_fails_the_patch() {
    let mut w = faulty(Inject::SemaphoreBusy);
    let e = start(&mut w).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::PatchSemaphore(sem::NOT_DL_SEM_FAIL))
    );
}

#[test]
fn a_failed_patch_still_releases_the_semaphore() {
    let mut w = faulty(Inject::PatchFails);
    let e = start(&mut w).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Mcu {
            cmd: Cmd::PATCH_FINISH_REQ,
            status: 1
        })
    );
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(
        log.commands.last().map(|c| c.0),
        Some(0x10),
        "semaphore released last"
    );
}

#[test]
fn a_firmware_that_never_boots() {
    let mut w = faulty(Inject::NeverReady);
    let e = start(&mut w).unwrap_err();
    assert_eq!(waited(&e), Some(Wait::N9Ready));
    assert_eq!(w.ctrl.escalation(&e), Escalation::Reset);
}

#[test]
fn a_truncated_patch_is_refused_and_the_semaphore_released() {
    let mut w = world(ModelConfig::default());
    w.fw.0.truncate(200);
    let e = start(&mut w).unwrap_err();
    assert_eq!(e.kind(), Kind::Invalid);
    assert!(matches!(e, Error::Invalid(Invalid::Firmware(_))));
    assert_eq!(w.ctrl.escalation(&e), Escalation::None);
    let log = w.sim.with_device(|m, _| m.log().clone());
    let ids: Vec<u16> = log.commands.iter().map(|c| c.0).collect();
    assert_eq!(ids, [0x04, 0x10, 0x10]);
    assert_eq!(log.downloads.len(), 0);
}

#[test]
fn a_firmware_assert_is_collected_then_recovered() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let dump: Vec<u8> = (0..5000u32).map(|i| (i % 251) as u8).collect();
    w.sim.with_device(|m, cx| m.assert_fw(cx, &dump, 1000));
    let mut buf = vec![0u8; 8192];
    let mut core = Coredump::new(&mut buf);
    let e = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |ib| {
            if let Inbound::Coredump(ev) = ib {
                core.push(ev);
            }
        }))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::FirmwareAssert));
    assert!(w.ctrl.detected().fw_assert);
    // The rest of the dump, as the caller keeps polling.
    w.sim.advance(Duration::from_millis(1));
    while let Some(ib) = w.ctrl.poll_mcu(&w.sim) {
        if let Inbound::Coredump(ev) = ib {
            core.push(ev);
        }
    }
    assert_eq!(core.bytes(), &dump[..]);
    assert_eq!(core.fragments(), 5);
    // Linux: mt792x_reset() after the dump.
    assert_eq!(w.ctrl.escalation(&e), Escalation::Reset);
    let fw = Firmware {
        patch: &w.fw.0,
        ram: &w.fw.1,
    };
    let (ctrl, tx, rx, sim) = (&mut w.ctrl, &mut w.tx, &mut w.rx, &w.sim);
    sim.run(ctrl.recover(sim, tx, rx, &fw)).unwrap();
    assert_eq!(w.ctrl.state(), State::Running);
    assert!(!w.ctrl.detected().fw_assert);
    w.post_rx();
    let (v, _) = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::REG_READ, &[0; 8], &mut |_| {}))
        .unwrap();
    assert_eq!(v, 0x5a5a_5a5a);
}

#[test]
fn recovery_retries_until_a_reset_succeeds() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    // The firmware answers the next 3 commands of the first reset
    // (NIC_POWER_CTRL needs none), then goes silent: that reset fails;
    // the fault is cleared before the second.
    w.sim.with_device(|m, _| {
        m.inject(Inject::SilentAfter(0));
    });
    let fw = Firmware {
        patch: &w.fw.0,
        ram: &w.fw.1,
    };
    let (ctrl, tx, rx, sim) = (&mut w.ctrl, &mut w.tx, &mut w.rx, &w.sim);
    let r = sim.run(ctrl.reset(sim, tx, rx, &fw));
    assert_eq!(
        waited(&r.unwrap_err()),
        Some(Wait::Response(Cmd::PATCH_SEM_CONTROL))
    );
    assert_eq!(ctrl.state(), State::Failed);
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.recover(sim, tx, rx, &fw)).unwrap();
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn a_lost_wfdma_configuration_is_reprogrammed() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    assert!(
        !w.sim
            .run(w.ctrl.reinit_if_needed(&w.sim, &mut w.tx, &mut w.rx))
            .unwrap()
    );
    w.sim.with_device(|m, _| m.lose_config());
    assert!(
        w.sim
            .run(w.ctrl.reinit_if_needed(&w.sim, &mut w.tx, &mut w.rx))
            .unwrap()
    );
    w.post_rx();
    // The firmware still runs (no subsystem reset) and still answers.
    let (v, _) = w
        .sim
        .run(w.ctrl.mcu(
            &w.sim,
            Cmd::REG_READ,
            &[1, 0, 0, 0, 0, 0, 0, 0],
            &mut |_| {},
        ))
        .unwrap();
    assert_eq!(v, 1 ^ 0x5a5a_5a5a);
}

#[test]
fn a_device_that_vanishes_mid_command_is_gone() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim.with_device(|m, _| {
        m.inject(Inject::Silent);
        m.vanish();
    });
    let e = w
        .sim
        .run(w.ctrl.mcu(&w.sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |_| {}))
        .unwrap_err();
    assert_eq!(e, Error::Gone);
    assert_eq!(w.ctrl.escalation(&e), Escalation::None);
    let irq = w.ctrl.irq_handle().take_irq();
    assert!(w.ctrl.on_irq(irq).gone);
}

#[test]
fn the_wrong_data_rings_are_refused() {
    let mut w = world(ModelConfig::default());
    let tx = mt76::TxRing::new(w.sim.alloc(16 * 8, 16), w.sim.mmio(), regs::tx_ring(3), 8).unwrap();
    let mut tx = tx;
    let fw = Firmware {
        patch: &w.fw.0,
        ram: &w.fw.1,
    };
    let e = w
        .sim
        .run(w.ctrl.start(&w.sim, &mut tx, &mut w.rx, &fw))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::NoQueue));
}
