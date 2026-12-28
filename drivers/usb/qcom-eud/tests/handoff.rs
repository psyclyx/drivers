//! Listener installation, route and clock ownership.
mod common;
use common::{PROTECTED, clean, protected, start, world};
use hw::{Kind, time::us};
use qcom_eud::{Config, Error, Fault, Invalid, Route, State, regs};
use qcom_eud_model::{Fault as Inject, ModelConfig, Monitor, clock};
use scm::{Mode, service};

#[test]
fn check_then_adopt_then_release() {
    let (s, mut c) = protected();
    start(&s, &mut c);
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.release_local(&s), Err(Invalid::Config.into()));
    s.with_device(|m, _| {
        assert_eq!(m.enabled(), 0x1f);
        assert!(m.reserved());
        assert_eq!(m.votes(), [true]);
        let requests = m.calls();
        assert_eq!(requests.len(), 2);
        assert_eq!(requests[0].command, service::IO_WRITE);
        assert_eq!(&requests[0].words()[..2], &[0x2000, 1]);
        assert_eq!(requests[1].command, service::IO_READ);
        assert!(requests.iter().all(|q| q.mode == Mode::Fast));
    });
    s.run(c.release(&s, &mut Monitor(&s))).unwrap();
    assert_eq!(c.state(), State::Bypass);
    assert_eq!(c.route(), Some(Route::Usb));
    s.with_device(|m, _| {
        assert!(!m.reserved());
        assert_eq!(m.enabled(), 3);
        let requests = m.calls();
        assert_eq!(requests.len(), 5);
        assert_eq!(requests[3].command, service::IO_WRITE);
        assert_eq!(&requests[3].words()[..2], &[0x1000, 0]);
        assert_eq!(requests[4].command, service::IO_READ);
    });
    s.run(c.stop(&s, &mut clock(&s))).unwrap();
    assert_eq!(c.route(), None);
    assert_eq!(
        s.run(c.start(&s, &mut Monitor(&s), &mut clock(&s))),
        Ok(Route::Usb)
    );
    assert!(c.irq_handle().is_err());
    s.run(c.stop(&s, &mut clock(&s))).unwrap();
    clean(&s);
}
#[test]
fn sm8850_sets_its_delays_only_where_the_vendor_does() {
    for active in [true, false] {
        let (s, mut c) = world(ModelConfig {
            config: Config::SM8850,
            active,
            ..ModelConfig::default()
        });
        let route = s
            .run_within(
                us(100),
                c.start(&s, &mut Monitor(&s), &mut async |_| panic!("no clock")),
            )
            .expect("bounded")
            .unwrap();
        assert_eq!(route != Route::Usb, active);
        s.with_device(|m, _| {
            assert!(m.enable_delay());
            assert_eq!(m.utmi_delay(), active.then_some(0xff));
            assert_eq!(m.calls().len(), 1);
            assert_eq!(m.calls()[0].words()[0], 0x088e_2000);
        });
        clean(&s);
    }
    let short = Config {
        utmi_delay: Some(27),
        ..Config::SM8850
    };
    assert!(!short.valid());
}
#[test]
fn inactive_routes_never_change_mask() {
    for config in [Config::DIRECT, PROTECTED] {
        let (s, mut c) = world(ModelConfig {
            config,
            active: false,
            enabled: 0x82,
            ..ModelConfig::default()
        });
        let route = if config == Config::DIRECT {
            s.run(c.start_local(&s, &mut clock(&s)))
        } else {
            s.run(c.start(&s, &mut Monitor(&s), &mut clock(&s)))
        };
        assert_eq!(route, Ok(Route::Usb));
        assert!(c.take_irq().is_err());
        s.run(c.suspend(&s, &mut clock(&s))).unwrap();
        s.run(c.resume(&s, &mut clock(&s))).unwrap();
        s.run(c.stop(&s, &mut clock(&s))).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.enabled(), 0x82);
            assert!(!m.reserved());
        });
        clean(&s);
    }
}
#[test]
fn listener_removal_preserves_firmware_handoff() {
    let (s, mut c) = world(ModelConfig {
        enabled: 0x85,
        ..ModelConfig::default()
    });
    s.run(c.start_local(&s, &mut clock(&s))).unwrap();
    s.with_device(|m, _| assert_eq!(m.enabled(), 0x9d));
    s.run(c.stop(&s, &mut clock(&s))).unwrap();
    s.with_device(|m, _| {
        assert!(m.reserved());
        assert_eq!(m.enabled(), 0x85);
        assert_eq!(m.calls(), []);
        assert_eq!(m.votes(), []);
    });
    s.run(c.start_local(&s, &mut clock(&s))).unwrap();
    c.release_local(&s).unwrap();
    assert_eq!(c.route(), Some(Route::Usb));
    clean(&s);
}
#[test]
fn protected_route_never_falls_back_to_local_io() {
    for deny in [1, 2] {
        let (s, mut c) = protected();
        assert_eq!(
            s.run(c.start_local(&s, &mut clock(&s))),
            Err(Invalid::Config.into())
        );
        s.with_device(|m, _| m.inject(Inject::Deny(deny)));
        assert_eq!(
            s.run(c.start(&s, &mut Monitor(&s), &mut clock(&s))),
            Err(Fault::Secure(Kind::Device).into())
        );
        assert_eq!(c.route(), None);
        s.with_device(|m, _| {
            assert_eq!(m.enabled(), 3);
            assert!(m.reserved());
        });
        s.run(c.stop(&s, &mut clock(&s))).unwrap();
        clean(&s);
    }
}
#[test]
fn protected_denial_and_lost_ack_resume_without_granting_phy() {
    for f in [
        Inject::Deny(3),
        Inject::Deny(4),
        Inject::Deny(5),
        Inject::Retain,
    ] {
        let (s, mut c) = protected();
        start(&s, &mut c);
        s.with_device(|m, _| m.inject(f));
        let result = s.run(c.release(&s, &mut Monitor(&s)));
        let cause = if f == Inject::Retain {
            Fault::Manager
        } else {
            Fault::Secure(Kind::Device)
        };
        assert_eq!(result, Err(Error::Device(cause)));
        assert_eq!(c.state(), State::Releasing);
        assert_eq!(c.route(), None);
        assert!(s.run(c.stop(&s, &mut clock(&s))).is_err());
        s.with_device(|m, _| m.inject(Inject::None));
        s.run(c.release(&s, &mut Monitor(&s))).unwrap();
        assert_eq!(c.route(), Some(Route::Usb));
        s.run(c.stop(&s, &mut clock(&s))).unwrap();
        clean(&s);
    }
}
#[test]
fn bad_local_readback_and_protected_all_ones() {
    let (s, mut c) = protected();
    s.with_device(|m, _| m.inject(Inject::Ignore(PROTECTED.mask)));
    assert_eq!(
        s.run(c.start(&s, &mut Monitor(&s), &mut clock(&s))),
        Err(Fault::Readback(PROTECTED.mask).into())
    );
    s.run(c.stop(&s, &mut clock(&s))).unwrap();
    s.with_device(|m, _| m.inject(Inject::None));
    let mut service = scm_model::Model::default();
    service.status(0);
    service.status(u64::from(u32::MAX));
    assert_eq!(
        s.run(c.start(&s, &mut service, &mut clock(&s))),
        Err(Error::Gone)
    );
    s.run(c.after_isolation(&s, &mut clock(&s))).unwrap();
    clean(&s);
}
#[test]
fn wake_retains_cable_change_and_clock_retries() {
    let (s, mut c) = protected();
    s.with_device(|m, _| m.inject(Inject::Clock(true)));
    assert_eq!(
        s.run(c.start(&s, &mut Monitor(&s), &mut clock(&s))),
        Err(Fault::Clock(true).into())
    );
    s.with_device(|m, _| m.inject(Inject::None));
    start(&s, &mut c);
    s.run(c.suspend(&s, &mut clock(&s))).unwrap();
    assert_eq!(c.state(), State::Suspended);
    assert!(c.take_irq().is_err());
    s.with_device(|m, _| {
        m.signal(Some(false), None, false);
        m.inject(Inject::Clock(true));
    });
    assert!(s.irq_asserted());
    assert!(s.run(c.resume(&s, &mut clock(&s))).is_err());
    assert_eq!(c.state(), State::Suspended);
    s.with_device(|m, _| m.inject(Inject::None));
    s.run(c.resume(&s, &mut clock(&s))).unwrap();
    assert_eq!(
        c.on_irq(c.take_irq().unwrap()).unwrap().attached,
        Some(false)
    );
    s.with_device(|m, _| m.inject(Inject::Clock(false)));
    assert!(s.run(c.stop(&s, &mut clock(&s))).is_err());
    assert_eq!(c.state(), State::Stopping);
    s.with_device(|m, _| m.inject(Inject::None));
    s.run(c.stop(&s, &mut clock(&s))).unwrap();
    s.with_device(|m, _| assert_eq!(m.votes(), [true, false, true, false]));
    clean(&s);
}
#[test]
fn cancelled_clock_and_stale_interrupt() {
    let (s, mut c) = protected();
    let mut stalled = async |_| core::future::pending::<bool>().await;
    assert!(
        s.run_within(us(3), c.start(&s, &mut Monitor(&s), &mut stalled))
            .is_none()
    );
    start(&s, &mut c);
    let sample = c.irq_handle().unwrap().take_irq().unwrap();
    s.run(c.stop(&s, &mut clock(&s))).unwrap();
    start(&s, &mut c);
    assert_eq!(c.on_irq(sample), Err(Invalid::Epoch.into()));
    clean(&s);
}
#[test]
fn interrupted_clock_edges_require_reconciliation_before_access() {
    for n in 1..=8 {
        let (s, mut c) = protected();
        let mut cut = sim::Interruption::new(n);
        let mut gate = async |on| {
            cut.around(|| s.with_device(|m, _| m.clocked() == on || m.clock(on)))
                .await
        };
        let outcome = s.run_within(us(10), async {
            c.start(&s, &mut Monitor(&s), &mut gate).await?;
            c.suspend(&s, &mut gate).await?;
            c.resume(&s, &mut gate).await?;
            c.stop(&s, &mut gate).await
        });
        assert!(outcome.is_none());
        assert!(c.irq_handle().is_err());
        s.run(c.stop(&s, &mut gate)).unwrap();
        assert!(cut.hit());
        s.with_device(|m, _| assert!(!m.clocked()));
        clean(&s);
    }
}
#[test]
fn bad_addresses_and_recovery_timing_rejected_before_io() {
    let (s, _) = protected();
    let mut short = PROTECTED;
    short.timeouts.detach = us(99);
    for cfg in [
        short,
        Config {
            mask: 0x27,
            ..PROTECTED
        },
        Config {
            mask: regs::INT_STATUS_1.offset,
            ..PROTECTED
        },
        Config {
            check: PROTECTED.manager,
            ..PROTECTED
        },
        Config {
            manager: Some(1),
            ..PROTECTED
        },
    ] {
        assert!(matches!(
            qcom_eud::Controller::new(s.mmio(), cfg),
            Err(Error::Invalid(Invalid::Config))
        ));
    }
    assert_eq!(s.records(), []);
}
