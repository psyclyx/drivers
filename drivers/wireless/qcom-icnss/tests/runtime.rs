//! QMI command correlation, service power and recovery.
mod common;
use common::*;
use qcom_icnss::{Band, Error, Fault, Invalid, Notice, Rail, Resource, State, Wait};
use qcom_icnss_model::{Fault as Inject, ModelConfig, WLAN};
use qmi::wlfw::{self, Indication, Mode, id};
use qmi::{Header, code};
#[test]
fn copy_engine_configuration_and_reference_counted_wake() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    assert_eq!(c.mode(), Some(Mode::Mission));
    assert_eq!(m.mode, Mode::Mission);
    assert_eq!(m.pipes, CONFIG.engines);
    assert_eq!(m.routes, CONFIG.routes);
    assert_eq!(m.shadow, CONFIG.shadow.unwrap());
    assert!(!p.held.contains(&Resource::Load(Rail::CxMx, 4000)));
    s.run(c.wake(&mut m, &s, true)).unwrap();
    s.run(c.wake(&mut m, &s, true)).unwrap();
    assert_eq!(c.wake_count(), 2);
    s.run(c.wake(&mut m, &s, false)).unwrap();
    assert!(m.awake);
    assert_eq!(s.run(c.suspend(&mut m, &s)), Err(Invalid::Wake.into()));
    s.run(c.wake(&mut m, &s, false)).unwrap();
    assert!(!m.awake);
    assert_eq!(s.run(c.wake(&mut m, &s, false)), Err(Invalid::Wake.into()));
    assert_eq!(m.ids().filter(|&n| n == id::SOC_WAKE).count(), 2);
    s.run(c.suspend(&mut m, &s)).unwrap();
    assert_eq!(c.state(), State::Suspended);
    assert!(m.asleep);
    s.run(c.resume(&mut m, &s)).unwrap();
    assert!(!m.asleep);
    s.run(c.modem_shutdown(&mut m, &s)).unwrap();
    s.run(c.stop(&mut m, &s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(m.mode, Mode::Off);
    assert_eq!(p.held.len(), 2);
}

#[test]
fn interrupted_votes_and_suspend_are_released_at_stop() {
    for operation in [id::SOC_WAKE, id::POWER_SAVE] {
        let (s, mut m, mut p) = world();
        let mut work = Work::new();
        let mut c = work.controller(&config());
        s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
        m.inject(operation, Inject::Silence);
        if operation == id::SOC_WAKE {
            cancel(c.wake(&mut m, &s, true));
            assert!(m.awake);
        } else {
            cancel(c.suspend(&mut m, &s));
            assert!(m.asleep);
        }
        assert_eq!(c.pending().unwrap().1.id, operation);
        assert_eq!(
            s.run(c.logging(&mut m, &s, true)),
            Err(Invalid::Pending.into())
        );
        s.run(c.stop(&mut m, &s, &mut async |r, on| p.change(r, on)))
            .unwrap();
        assert!(!m.awake && !m.asleep);
        assert_eq!(c.state(), State::Ready);
    }
}
#[test]
fn cancellation_during_backpressure_commits_no_wake_reference() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    m.block(1);
    cancel(c.wake(&mut m, &s, true));
    assert_eq!(c.wake_count(), 0);
    assert!(c.pending().is_none());
    s.run(c.wake(&mut m, &s, true)).unwrap();
    assert!(m.awake);
}
#[test]
fn firmware_and_transport_rejection_are_distinct() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    m.inject(id::WLAN_CFG, Inject::Reject(code::INVALID_ID));
    assert_eq!(
        s.run(c.enable(
            &mut m,
            &s,
            &mut async |r, on| p.change(r, on),
            &CONFIG,
            Mode::Mission
        )),
        Err(Fault::Rejected(id::WLAN_CFG, code::INVALID_ID).into())
    );
    assert_eq!(c.state(), State::Ready);
    assert!(!c.powered());
    m.block(100);
    assert!(matches!(
        s.run(c.logging(&mut m, &s, true)),
        Err(Error::Timeout {
            waiting_for: Wait::Send,
            ..
        })
    ));
    assert!(c.pending().is_none());
    m.vanish();
    assert_eq!(s.run(c.logging(&mut m, &s, true)), Err(Error::Gone));
    assert_eq!(c.state(), State::Removed);
    assert_eq!(c.assignments(), 2);
}

#[test]
fn timed_out_mode_is_conservatively_released() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    m.inject(id::WLAN_MODE, Inject::Silence);
    assert!(matches!(
        s.run(bring_up(&mut c, &s, &mut m, &mut p)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply(id::WLAN_MODE),
            ..
        })
    ));
    assert_eq!(m.mode, Mode::Mission);
    assert!(c.powered());
    assert_eq!(c.state(), State::Enabling);
    m.inject(id::WLAN_MODE, Inject::Reject(code::INTERNAL));
    assert_eq!(
        s.run(c.stop(&mut m, &s, &mut async |r, on| p.change(r, on))),
        Err(Fault::Rejected(id::WLAN_MODE, code::INTERNAL).into())
    );
    assert!(c.powered());
    assert_eq!(c.state(), State::Stopping);
    s.run(c.stop(&mut m, &s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(m.mode, Mode::Off);
    assert!(!c.powered());
}

#[test]
fn malformed_reply_requires_teardown() {
    for fault in [Inject::Oversize, Inject::Truncate] {
        let (s, mut m, mut p) = world();
        let mut work = Work::new();
        let mut c = work.controller(&config());
        s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
        m.inject(id::INI, fault);
        let result = s.run(c.logging(&mut m, &s, false));
        assert!(matches!(
            result,
            Err(Error::Device(Fault::Length | Fault::Wire(_)))
        ));
        assert!(c.pending().is_some());
        s.run(c.stop(&mut m, &s, &mut async |r, on| p.change(r, on)))
            .unwrap();
        assert!(c.pending().is_none());
    }
}
#[test]
fn asynchronous_indications_do_not_steal_replies() {
    let (s, mut m, mut p) = world_with(ModelConfig {
        blocked: 2,
        latency: 2,
        ..ModelConfig::default()
    });
    let mut work = Work::new();
    let mut c = work.controller(&config());
    m.inject(id::MSA_READY, Inject::Stale);
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    m.notify(Indication::Pins(wlfw::Pins {
        power: Some(3),
        phy: Some(1),
        rf: Some(8),
    }));
    m.notify(Indication::Xo(55));
    m.notify(Indication::Calibrated(Some(2048)));
    m.inject(id::DYNAMIC_FEATURE_MASK, Inject::OtherPeer);
    let features = s.run(c.update_features(&mut m, &s, Some(9))).unwrap();
    assert_eq!(features.previous, Some(1));
    assert_eq!(features.current, Some(9));
    assert_eq!(c.notifications().pins.unwrap().rf, Some(8));
    assert_eq!(c.notifications().upload_size, Some(2048));
    assert_eq!(c.notifications().xo, Some(55));
    let mut bytes = [0; 7];
    Header::indication(0x99).write(&mut bytes, 0).unwrap();
    m.post(WLAN.address, &bytes);
    assert_eq!(c.pump(&mut m, &s), Ok(Some(Notice::Unknown(0x99))));
}

#[test]
fn restart_during_command_supersedes_unconfirmed_reply() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    m.inject(id::INI, Inject::Restart);
    assert_eq!(
        s.run(c.logging(&mut m, &s, false)),
        Err(Fault::Restart.into())
    );
    assert_eq!(c.state(), State::Restart);
    assert_eq!(
        c.notifications().restart.unwrap().function.unwrap().bytes(),
        b"restart"
    );
    assert!(!c.notifications().ready);
    s.run(c.restart_ack(&mut m, &s)).unwrap();
    assert!(m.restart_ack);
    assert_eq!(c.state(), State::Failed);
    assert!(c.powered());
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
    assert_eq!(c.notifications().restart, None);
}

#[test]
fn adc_hysteresis_and_charge_steps_suppress_redundant_transactions() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    let low = s.run(c.battery(&mut m, &s, 3_400_000)).unwrap();
    assert_eq!(low.band, Band::Low);
    assert_eq!(low.high, Some(3_470_000));
    s.run(c.battery(&mut m, &s, 3_300_000)).unwrap();
    s.run(c.battery(&mut m, &s, 3_480_000)).unwrap();
    let high = s.run(c.battery(&mut m, &s, 3_720_000)).unwrap();
    assert_eq!(high.low, Some(3_580_000));
    assert_eq!(high.high, None);
    m.inject(id::VBATT, Inject::Reject(code::INTERNAL));
    assert!(s.run(c.charge_level(&mut m, &s, 42)).is_err());
    for percent in [42, 37, 55, 72, 95] {
        s.run(c.charge_level(&mut m, &s, percent)).unwrap();
    }
    assert_eq!(
        s.run(c.charge_level(&mut m, &s, 0)),
        Err(Invalid::Voltage.into())
    );
    assert_eq!(
        m.voltages,
        [
            3_400_000, 3_480_000, 3_720_000, 3_000_000, 3_100_000, 3_300_000
        ]
    );
}
