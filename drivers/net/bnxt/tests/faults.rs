//! Firmware health and recovery against the model: the watchdog's two
//! sensors, RESET_NOTIFY, Linux's reset ladder with the host-performed
//! reset, a firmware that never comes back, and a device that vanishes.

mod common;

use bnxt::ctrl::State;
use bnxt::health::{Cause, Escalation};
use bnxt::wire::AsyncCmpl;
use bnxt::wire::event::id;
use bnxt::{Error, Notice, Reaction, TxFlags, Wait};
use bnxt_model::ModelConfig;
use common::*;
use hw::Kind;
use hw::time::{ms, s};

fn event(event_id: u16, data1: u32) -> AsyncCmpl {
    AsyncCmpl {
        event_id,
        data1,
        data2: 0,
        timestamp_lo: 0,
        timestamp_hi: 0,
    }
}

/// Drain the event ring and apply each event.
fn events(sim: &S, ctrl: &mut Ctrl, eth: &mut Eth) -> Vec<Reaction> {
    let mut out = Vec::new();
    while let Some(n) = eth.ev.poll(sim) {
        let Notice::Event(e) = n else { panic!("{n:?}") };
        out.push(ctrl.on_event(e));
    }
    eth.ev.arm(sim);
    out
}

/// A loopback frame out and back.
fn ping(sim: &S, ctrl: &Ctrl, eth: &mut Eth, seed: u8) {
    let mac = ctrl.detected().mac().octets();
    let data = frame(mac, 100, seed);
    let (_b, seg) = tx_buf(sim, &data);
    eth.tx.transmit(sim, &[seg], TxFlags::default()).unwrap();
    sim.tick();
    eth.tx.reap(sim).unwrap().unwrap();
    let r = eth.rx.receive(sim).unwrap().unwrap();
    assert_eq!(read_back(&eth.bufs[usize::from(r.slot)], 100), data);
    eth.refill(sim);
    eth.tx.update(sim);
    eth.rx.update(sim);
}

fn armed_world() -> (S, Ctrl, Eth, bnxt::HealthMonitor) {
    let (sim, mut ctrl) = world(ModelConfig {
        loopback: true,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    let mut health = ctrl.health_monitor().expect("error recovery capable");
    // The firmware turns the watchdog on (primary function).
    assert!(sim.with_device(|m, cx| m.send_event(cx, event(id::ERROR_RECOVERY, 0x3))));
    let r = events(&sim, &mut ctrl, &mut eth);
    assert_eq!(
        r,
        [Reaction::Watchdog {
            enabled: true,
            primary: true
        }]
    );
    assert_eq!(health.arm(ctrl.mmio(), true), Some(0x8000));
    (sim, ctrl, eth, health)
}

/// Linux's recovery: stop, recover, enable, allocate again.
fn recover_and_reopen(sim: &S, ctrl: &mut Ctrl, eth: Eth, esc: Escalation, primary: bool) -> Eth {
    let Escalation::Recover {
        min_wait, max_wait, ..
    } = esc
    else {
        panic!("{esc:?}")
    };
    drop(eth); // the rings died with the firmware
    sim.run(ctrl.recover(sim, primary, min_wait, max_wait))
        .expect("recover");
    assert_eq!(ctrl.state(), State::New);
    bring_up(sim, ctrl);
    open_eth(sim, ctrl, false)
}

#[test]
fn a_stopped_heartbeat_escalates_and_the_primary_resets_the_chip() {
    let (sim, mut ctrl, mut eth, mut health) = armed_world();
    ping(&sim, &ctrl, &mut eth, 1);
    let mut now = sim.now();
    for _ in 0..3 {
        settle(&sim, s(1));
        now = sim.now();
        assert_eq!(health.poll(ctrl.mmio(), now).escalation, Escalation::None);
    }
    sim.with_device(|m, _| m.inject(bnxt_model::Fault::HeartbeatStop));
    let _ = now;
    // The first poll after the stop reads the value it froze at.
    settle(&sim, s(1));
    assert_eq!(
        health.poll(ctrl.mmio(), sim.now()).escalation,
        Escalation::None
    );
    settle(&sim, s(1));
    let p = health.poll(ctrl.mmio(), sim.now());
    assert!(
        matches!(
            p.escalation,
            Escalation::Recover {
                cause: Cause::HeartbeatStopped { .. },
                ..
            }
        ),
        "{p:?}"
    );
    assert_eq!(sim.with_device(|m, _| m.reset_count()), 0);
    let mut eth = recover_and_reopen(&sim, &mut ctrl, eth, p.escalation, true);
    assert_eq!(
        sim.with_device(|m, _| m.reset_count()),
        1,
        "the host reset sequence reset the chip"
    );
    ping(&sim, &ctrl, &mut eth, 2);
}

#[test]
fn a_moved_reset_counter_escalates() {
    let (sim, mut ctrl, eth, mut health) = armed_world();
    settle(&sim, s(1));
    assert_eq!(
        health.poll(ctrl.mmio(), sim.now()).escalation,
        Escalation::None
    );
    sim.with_device(bnxt_model::BnxtModel::reset_firmware);
    settle(&sim, s(1));
    let p = health.poll(ctrl.mmio(), sim.now());
    assert!(
        matches!(
            p.escalation,
            Escalation::Recover {
                cause: Cause::ResetCounted { from: 0, to: 1 },
                ..
            }
        ),
        "{p:?}"
    );
    // Not the primary: wait and poll, no reset of our own.
    let mut eth2 = recover_and_reopen(&sim, &mut ctrl, eth, p.escalation, false);
    assert_eq!(sim.with_device(|m, _| m.reset_count()), 1);
    ping(&sim, &ctrl, &mut eth2, 3);
    let _ = &mut health;
    let _ = &mut eth2;
}

#[test]
fn reset_notify_escalates_with_the_firmwares_waits() {
    let (sim, mut ctrl, mut eth, _health) = armed_world();
    assert!(sim.with_device(|m, cx| {
        m.send_event(
            cx,
            AsyncCmpl {
                timestamp_lo: 3,
                timestamp_hi: 40,
                ..event(id::RESET_NOTIFY, 0x0200)
            },
        )
    }));
    let r = events(&sim, &mut ctrl, &mut eth);
    assert_eq!(
        r,
        [Reaction::Escalate(Escalation::Recover {
            cause: Cause::ResetNotify { fatal: true },
            min_wait: ms(300),
            max_wait: s(4),
        })]
    );
    sim.with_device(bnxt_model::BnxtModel::reset_firmware);
    let Reaction::Escalate(esc) = r[0] else {
        unreachable!()
    };
    let mut eth = recover_and_reopen(&sim, &mut ctrl, eth, esc, false);
    ping(&sim, &ctrl, &mut eth, 4);
}

#[test]
fn a_firmware_that_never_returns_fails_the_recovery() {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            reboot: hw::time::s(3600),
            ..ModelConfig::default()
        },
        fast(),
    );
    bring_up(&sim, &mut ctrl);
    sim.with_device(bnxt_model::BnxtModel::reset_firmware);
    let e = sim
        .run(ctrl.recover(&sim, false, ms(10), ms(200)))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::FwReady,
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn commands_during_a_firmware_reset_time_out_and_report_it() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(bnxt_model::Fault::FwReset));
    let e = sim.run(ctrl.update_link(&sim)).unwrap_err();
    // The status word reads "booting" while the firmware is down.
    assert_eq!(e.kind(), Kind::Device, "{e:?}");
}

#[test]
fn a_vanished_device_is_gone_everywhere() {
    let (sim, mut ctrl, mut eth, mut health) = armed_world();
    ping(&sim, &ctrl, &mut eth, 5);
    sim.with_device(|m, _| m.vanish());
    let e = sim.run(ctrl.update_link(&sim)).unwrap_err();
    assert_eq!(e, Error::Gone);
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(
        health.poll(ctrl.mmio(), sim.now()).escalation,
        Escalation::Gone
    );
    // Nothing completes, nothing hangs.
    assert!(eth.tx.reap(&sim).is_none());
    assert!(eth.rx.receive(&sim).is_none());
}
