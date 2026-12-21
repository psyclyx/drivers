//! Rescue boots, interrupted transfers and preserved ownership.
mod common;
use common::{bring_up, cfg, channel, make, open, ports, setup, stop, work, world, world_with};
use gcip::kci::{Opcode, REVERSE, Response};
use gcip_mailbox_model::Faults as QueueFaults;
use gcip_runtime::Domain;
use gcip_runtime_model::Fault as PlatformFault;
use google_gsa_model::{Fault as AuthFault, manager::Fault as Remote};
use google_gxp::{Boot, Context, Error, Fault, Invalid, Line, State, Unsupported, Wait, regs};
use google_gxp_model::{Faults, ModelConfig, fixture::Files};
use gsa::{Image, Ownership};
use hw::{Kind, exec::step, time::us};

fn cancel(op: impl core::future::Future) {
    let mut f = core::pin::pin!(op);
    assert!(step(f.as_mut()).is_pending());
}

#[test]
fn initialized_management_psm_transitions_through_active() {
    for level in 0..4 {
        let s = world_with(ModelConfig {
            initialized: Some(level),
            ..ModelConfig::default()
        });
        let (mut owner, mut p) = bring_up(&s);
        assert_eq!(owner.snapshot(&s).unwrap().mcu & 15, 0);
        s.with_device(|m, _| assert_eq!(m.register(regs::PSM_CFG.at(3, 4096)), 0));
        stop(&s, &mut owner, &mut p);
    }
}
#[test]
fn clamp_mode_is_refused_without_passing_through_identities() {
    let s = world_with(ModelConfig {
        mode: gs_ssmt::Mode::Clamp,
        ..ModelConfig::default()
    });
    let (mut owner, mut p) = setup(&s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    assert_eq!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images))),
        Err(Unsupported::Routing.into())
    );
    assert_eq!(owner.ownership(), Ownership::Loaded);
    s.with_device(|m, _| {
        assert_eq!(m.boots(), []);
        for bank in &m.routes {
            assert_eq!(bank.word(gs_ssmt::Field::WriteVid, 1), Some(0));
        }
    });
    stop(&s, &mut owner, &mut p);
}
#[test]
fn failure_before_boot_restores_partial_shareability_and_power() {
    for faults in [
        Faults {
            share: true,
            ..Faults::default()
        },
        Faults {
            stuck: Some(4),
            ..Faults::default()
        },
        Faults {
            stuck: Some(3),
            ..Faults::default()
        },
    ] {
        let s = world();
        let (mut owner, mut p) = setup(&s);
        s.with_device(|m, _| m.inject(faults));
        let files = Files::new(3);
        let images = files.parse().unwrap();
        let err = s
            .run(owner.start(&s, &mut p.services(), &Boot::new(&images)))
            .unwrap_err();
        if faults.share {
            assert!(matches!(err, Error::Device(Fault::Readback(_))));
        } else {
            assert!(matches!(
                err,
                Error::Timeout {
                    waiting_for: Wait::Power,
                    ..
                }
            ));
        }
        assert_eq!(owner.state(), State::Failed);
        assert!(p.power.powered());
        s.with_device(|m, _| m.inject(Faults::default()));
        stop(&s, &mut owner, &mut p);
    }
}
#[test]
fn cancelled_power_application_never_releases_early() {
    for skip in 0..3 {
        let s = world();
        let (mut owner, mut p) = setup(&s);
        let files = Files::new(3);
        let images = files.parse().unwrap();
        p.power.inject(skip, PlatformFault::Hold);
        cancel(owner.start(&s, &mut p.services(), &Boot::new(&images)));
        assert_eq!(owner.state(), State::Preparing);
        assert_eq!(owner.ownership(), Ownership::Loaded);
        assert!(p.power.powered());
        assert_eq!(
            s.run(owner.start(&s, &mut p.services(), &Boot::new(&images))),
            Err(Invalid::State.into())
        );
        stop(&s, &mut owner, &mut p);
    }
}
#[test]
fn firmware_load_timeout_keeps_authentication_buffers_live() {
    let s = world();
    let (mut owner, mut p) = setup(&s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    s.with_device(|m, _| m.gsa.fault = Some(AuthFault::Stall));
    assert!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images)))
            .is_err()
    );
    assert!(owner.pending());
    assert!(!p.power.powered());
    s.with_device(|m, _| m.gsa.complete());
    stop(&s, &mut owner, &mut p);
    assert!(!owner.pending());
}
#[test]
fn partial_authentication_is_unloaded_before_reuse() {
    let s = world();
    let (mut owner, mut p) = setup(&s);
    s.with_device(|m, _| {
        m.gsa.services =
            google_gsa_model::manager::Services::new(core::num::NonZeroU8::new(2).unwrap());
    });
    let files = Files::new(3);
    let images = files.parse().unwrap();
    assert!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images)))
            .is_err()
    );
    s.with_device(|m, _| assert_eq!(m.gsa.services.bodies(Image::Dsp).len(), 2));
    assert!(p.power.idle());
    stop(&s, &mut owner, &mut p);
}
#[test]
fn rejected_reservation_never_stops_a_foreign_processor() {
    let s = world();
    let (mut owner, mut p) = setup(&s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    s.with_device(|m, _| m.gsa.services.inject(Image::Dsp, Remote::State(3)));
    assert!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images)))
            .is_err()
    );
    assert_eq!(owner.ownership(), Ownership::Free);
    stop(&s, &mut owner, &mut p);
    s.with_device(|m, _| {
        assert_eq!(m.gsa.services.log.len(), 1);
        assert_eq!(m.gsa.log.iter().filter(|entry| entry.0 == 240).count(), 0);
    });
}
#[test]
fn delayed_manager_reply_is_drained_without_replaying_shutdown() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    s.with_device(|m, _| m.gsa.services.inject(Image::Dsp, Remote::Delay(30)));
    assert!(matches!(
        s.run(owner.stop(&s, &mut p.services())),
        Err(Error::Timeout {
            waiting_for: Wait::Manager,
            ..
        })
    ));
    assert!(p.power.powered());
    assert!(owner.pending());
    stop(&s, &mut owner, &mut p);
    s.with_device(|m, _| {
        assert_eq!(
            m.gsa
                .services
                .log
                .iter()
                .filter(|entry| entry.1 == [1, 0, 0, 0, 4, 0, 0, 0])
                .count(),
            1
        );
    });
}
#[test]
fn malformed_shutdown_requires_rebinding_the_channel() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    s.with_device(|m, _| m.gsa.services.inject(Image::Dsp, Remote::Tag));
    assert!(s.run(owner.stop(&s, &mut p.services())).is_err());
    assert!(s.run(owner.stop(&s, &mut p.services())).is_err());
    assert!(p.power.powered());
    p.manager = channel(&s);
    stop(&s, &mut owner, &mut p);
}
#[test]
fn late_unload_holds_the_reservation_even_after_power_off() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    s.run(owner.quiesce(&s, &mut p.services())).unwrap();
    s.with_device(|m, _| m.gsa.services.inject(Image::Dsp, Remote::Delay(30)));
    assert!(matches!(
        s.run(owner.release(&s, &mut p.services())),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(owner.state(), State::Quiesced);
    assert!(p.power.idle());
    assert!(owner.pending());
    assert_eq!(owner.ownership(), Ownership::Loaded);
    s.run(owner.release(&s, &mut p.services())).unwrap();
    p.end(&s);
}
#[test]
fn startup_retries_local_reset_before_full_power_cycle() {
    for (silent, expected) in [(1, &[0, 0][..]), (2, &[0, 0, 1, 0][..])] {
        let s = world();
        s.with_device(|m, _| {
            m.inject(Faults {
                silent,
                ..Faults::default()
            });
        });
        let (mut owner, mut p) = bring_up(&s);
        s.with_device(|m, _| assert_eq!(m.boots(), expected));
        stop(&s, &mut owner, &mut p);
    }
}
#[test]
fn retries_have_a_finite_shutdown_fallback() {
    let s = world();
    let mut config = cfg();
    config.retries.reboot = 0;
    let mut owner = make(&s, s.mmio(), &config);
    let mut p = ports(&s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    s.with_device(|m, _| {
        m.inject(Faults {
            silent: 2,
            ..Faults::default()
        });
    });
    assert!(matches!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images))),
        Err(Error::Timeout {
            waiting_for: Wait::Queue,
            ..
        })
    ));
    stop(&s, &mut owner, &mut p);
    s.with_device(|m, _| assert_eq!(m.boots(), [0, 0, 1]));
}
#[test]
fn watchdog_invalidates_work_until_quiescence() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let client = open(&s, &mut owner, &mut p, 1);
    let ticket = owner.submit(&s, client, work()).unwrap();
    s.with_device(|m, _| m.watchdog());
    let irq = owner
        .irq_handle(Line::Watchdog)
        .take_irq()
        .unwrap()
        .unwrap();
    assert_eq!(
        owner.on_irq(&s, irq),
        Err(Error::Device(Fault::Crash(0x100)))
    );
    s.with_device(|m, _| {
        assert!(!m.fired());
        assert_eq!(m.register(regs::WDOG_CONTROL) & 1, 0);
    });
    assert_eq!(owner.submit(&s, client, work()), Err(Invalid::State.into()));
    assert_eq!(owner.discard(ticket), Err(Invalid::State.into()));
    s.run(owner.quiesce(&s, &mut p.services())).unwrap();
    assert_eq!(
        s.run(owner.release(&s, &mut p.services())),
        Err(Invalid::Busy.into())
    );
    assert!(p.power.attached(Domain::Client(1)));
    assert_eq!(owner.discard(ticket), Ok(client));
    s.run(owner.release(&s, &mut p.services())).unwrap();
    p.end(&s);
}
#[test]
fn firmware_crash_triggers_recovery_boot() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    s.with_device(|m, cx| {
        m.control.reverse(
            cx,
            Response {
                sequence: REVERSE,
                code: 7,
                argument: 0,
                value: 4,
            },
        );
    });
    assert_eq!(
        owner.service(&s, &mut p.power),
        Err(Error::Device(Fault::Crash(4)))
    );
    stop(&s, &mut owner, &mut p);
    s.with_device(|m, _| assert_eq!(m.boots(), [0, 1]));
}
#[test]
fn refusal_or_timeout_during_recovery_does_not_retire_the_image() {
    for timeout in [false, true] {
        let s = world();
        let (mut owner, mut p) = bring_up(&s);
        s.with_device(|m, _| {
            m.inject(Faults {
                no_shutdown: true,
                no_reset: timeout,
                denials: 3,
                ..Faults::default()
            });
        });
        let e = s.run(owner.stop(&s, &mut p.services())).unwrap_err();
        if timeout {
            assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Reset,
                    ..
                }
            ));
        } else {
            assert_eq!(e, Error::Device(Fault::Denied));
        }
        assert_eq!(owner.ownership(), Ownership::Running);
        assert!(p.power.powered());
        s.with_device(|m, _| {
            assert_eq!(m.register(regs::PSM_DEBUG_CFG.at(3, 4096)), 0);
            m.inject(Faults::default());
        });
        stop(&s, &mut owner, &mut p);
    }
}
#[test]
fn incomplete_client_context_is_revoked_on_cleanup() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    p.power.inject(2, PlatformFault::Hold);
    cancel(owner.open(
        &s,
        &mut p.power,
        Context {
            id: 1,
            cores: 3,
            scratch: &[],
            payload: &[],
        },
    ));
    assert_eq!(owner.state(), State::Updating);
    assert_eq!(owner.clients().count(), 1);
    stop(&s, &mut owner, &mut p);
}
#[test]
fn cancelled_kci_operation_keeps_domain_pinned_until_reset() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    s.with_device(|m, _| {
        m.control.inject(QueueFaults {
            stall: true,
            ..QueueFaults::default()
        });
    });
    cancel(owner.frequency(&s, &mut p.power, 0, 10));
    assert!(owner.pending());
    assert_eq!(owner.state(), State::Updating);
    stop(&s, &mut owner, &mut p);
}
#[test]
fn mailbox_corruption_preserves_the_unresolved_ticket() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let client = open(&s, &mut owner, &mut p, 2);
    s.with_device(|m, _| {
        m.user.inject(QueueFaults {
            client: true,
            ..QueueFaults::default()
        });
    });
    let ticket = owner.submit(&s, client, work()).unwrap();
    assert!(s.run(owner.wait(&s)).is_err());
    assert_eq!(owner.state(), State::Failed);
    assert_eq!(owner.tickets().collect::<Vec<_>>(), [ticket]);
    s.run(owner.quiesce(&s, &mut p.services())).unwrap();
    owner.discard(ticket).unwrap();
    s.run(owner.release(&s, &mut p.services())).unwrap();
    p.end(&s);
}
#[test]
fn cancelled_graceful_stop_restarts_recovery_without_replaying_kci() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    cancel(owner.quiesce(&s, &mut p.services()));
    s.advance(us(20));
    stop(&s, &mut owner, &mut p);
    s.with_device(|m, _| {
        let count = m
            .control
            .commands()
            .iter()
            .filter(|v| v.operation == gcip_mailbox_model::Operation::Control(Opcode::Shutdown))
            .count();
        assert_eq!(count, 1);
    });
}
#[test]
fn cancelled_resource_release_is_retryable() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let client = open(&s, &mut owner, &mut p, 1);
    assert_eq!(client.id(), 1);
    s.run(owner.quiesce(&s, &mut p.services())).unwrap();
    p.power.inject(1, PlatformFault::After(Kind::Device));
    assert!(s.run(owner.release(&s, &mut p.services())).is_err());
    assert!(p.power.powered());
    assert_eq!(owner.state(), State::Quiesced);
    s.run(owner.release(&s, &mut p.services())).unwrap();
    p.end(&s);
}
#[test]
fn terminal_removal_requires_confirmed_external_reset() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let client = open(&s, &mut owner, &mut p, 1);
    let ticket = owner.submit(&s, client, work()).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(owner.poll(&s), Err(Error::Gone));
    assert_eq!(owner.state(), State::Gone);
    assert_eq!(s.run(owner.stop(&s, &mut p.services())), Err(Error::Gone));
    assert_eq!(owner.discard(ticket), Err(Invalid::State.into()));
    owner.reset_after_removal(&s).unwrap();
    owner.discard(ticket).unwrap();
    assert_eq!(owner.state(), State::Gone);
    assert!(p.power.powered());
}

#[test]
fn cancelled_psm_transition_restores_automated_control() {
    let s = world_with(ModelConfig {
        initialized: Some(1),
        ..ModelConfig::default()
    });
    let (mut owner, mut p) = setup(&s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    let cfg = regs::PSM_CFG.at(3, 4096);
    {
        let mut services = p.services();
        let boot = Boot::new(&images);
        let mut op = core::pin::pin!(owner.start(&s, &mut services, &boot));
        for _ in 0..128 {
            assert!(step(op.as_mut()).is_pending());
            if s.with_device(|m, _| m.register(cfg)) != 0 {
                break;
            }
            s.advance(us(5));
        }
    }
    assert_ne!(s.with_device(|m, _| m.register(cfg)), 0);
    stop(&s, &mut owner, &mut p);
    assert_eq!(s.with_device(|m, _| m.register(cfg)), 0);
}
