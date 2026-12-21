//! Cancellation points, fault recovery and DMA revocation ordering.
mod common;
use common::{bring_up, channel, context, open, payload, setup, stop, work, world, world_with};
use gcip::kci::{Opcode, REVERSE, Response};
use gcip_mailbox_model::{Faults as QueueFaults, Operation};
use gcip_runtime::Domain;
use gcip_runtime_model::Fault as PlatformFault;
use google_edgetpu::{Boot, Error, Fault, Invalid, Link, State, Unsupported, Wait};
use google_edgetpu_model::{Faults, ModelConfig};
use google_gsa_model::{Fault as AuthFault, manager::Fault as Remote};
use gsa::{Image, Ownership};
use hw::{Kind, exec::step, time::us};
fn cancel(op: impl core::future::Future) {
    let mut f = core::pin::pin!(op);
    assert!(step(f.as_mut()).is_pending());
}
#[test]
fn clamp_mode_is_refused_without_passing_through_identities() {
    let s = world_with(ModelConfig {
        mode: gs_ssmt::Mode::Clamp,
        ..ModelConfig::default()
    });
    let (mut owner, file, mut p) = setup(&s);
    let images = file.parse().unwrap();
    assert_eq!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images))),
        Err(Unsupported::Routing.into())
    );
    assert_eq!(owner.ownership(), Ownership::Loaded);
    s.with_device(|m, _| {
        assert_eq!(m.starts(), 0);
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
            stuck: Some(0),
            ..Faults::default()
        },
        Faults {
            stuck: Some(3),
            ..Faults::default()
        },
    ] {
        let s = world();
        let (mut owner, file, mut p) = setup(&s);
        s.with_device(|m, _| m.inject(faults));
        let images = file.parse().unwrap();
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
        let (mut owner, file, mut p) = setup(&s);
        let images = file.parse().unwrap();
        p.power.inject(skip, PlatformFault::Hold);
        cancel(owner.start(&s, &mut p.services(), &Boot::new(&images)));
        assert_eq!(owner.state(), State::Preparing);
        assert_eq!(owner.ownership(), Ownership::Reserved);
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
    let (mut owner, file, mut p) = setup(&s);
    let images = file.parse().unwrap();
    s.with_device(|m, _| m.gsa.fault = Some(AuthFault::Stall));
    assert!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images)))
            .is_err()
    );
    assert!(owner.pending());
    assert!(p.power.powered());
    s.with_device(|m, _| m.gsa.complete());
    stop(&s, &mut owner, &mut p);
    assert!(!owner.pending());
}

#[test]
fn rejected_reservation_never_stops_a_foreign_processor() {
    let s = world();
    let (mut owner, file, mut p) = setup(&s);
    let images = file.parse().unwrap();
    s.with_device(|m, _| m.gsa.services.inject(Image::Tpu, Remote::State(2)));
    assert!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images)))
            .is_err()
    );
    assert_eq!(owner.ownership(), Ownership::Free);
    stop(&s, &mut owner, &mut p);
    s.with_device(|m, _| {
        assert_eq!(m.gsa.services.log.len(), 1);
        assert_eq!(m.gsa.services.bodies(Image::Tpu).len(), 0);
    });
}

#[test]
fn delayed_manager_reply_is_drained_without_replaying_shutdown() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    s.with_device(|m, _| m.gsa.services.inject(Image::Tpu, Remote::Delay(30)));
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
    s.with_device(|m, _| m.gsa.services.inject(Image::Tpu, Remote::Tag));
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
    s.with_device(|m, _| m.gsa.services.inject(Image::Tpu, Remote::Delay(30)));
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
            .filter(|v| v.operation == Operation::Control(Opcode::Shutdown))
            .count();
        assert_eq!(count, 1);
    });
}

#[test]
fn cancelled_resource_release_is_retryable() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let client = open(&s, &mut owner, &mut p, 1);
    assert_eq!(client.pasid(), 1);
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
fn failed_graceful_shutdown_reboots_only_the_cpu_before_a_second_request() {
    let s = world();
    let (mut c, mut p) = bring_up(&s);
    s.with_device(|m, _| {
        m.control.inject(QueueFaults {
            reject: Some((Opcode::Shutdown, 7)),
            ..QueueFaults::default()
        });
    });
    stop(&s, &mut c, &mut p);
    assert_eq!(c.last_error(), Some(Fault::Status(7).into()));
    s.with_device(|m, _| {
        assert_eq!(m.starts(), 2);
        let count = |op| {
            m.control
                .commands()
                .iter()
                .filter(|v| v.operation == Operation::Control(op))
                .count()
        };
        assert_eq!(count(Opcode::Shutdown), 2);
        assert_eq!(count(Opcode::Log), 1);
    });
}

#[test]
fn shutdown_timeout_leaves_a_diagnostic_and_uses_the_manager() {
    let s = world();
    let (mut c, mut p) = bring_up(&s);
    s.with_device(|m, _| {
        m.inject(Faults {
            no_shutdown: true,
            ..Faults::default()
        });
    });
    stop(&s, &mut c, &mut p);
    assert!(matches!(
        c.last_error(),
        Some(Error::Timeout {
            waiting_for: Wait::Shutdown,
            ..
        })
    ));
    assert_eq!(c.ownership(), Ownership::Free);
}

#[test]
fn unresponsive_firmware_can_be_reloaded_after_a_halt() {
    let s = world();
    let (mut c, file, mut p) = setup(&s);
    let image = file.parse().unwrap();
    let boot = Boot::new(&image);
    s.with_device(|m, _| {
        m.inject(Faults {
            silent: 1,
            ..Faults::default()
        });
    });
    assert!(matches!(
        s.run(c.start(&s, &mut p.services(), &boot)),
        Err(Error::Timeout {
            waiting_for: Wait::Queue,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(c.pending());
    assert!(p.power.attached(Domain::Firmware));
    s.run(c.stop(&s, &mut p.services())).unwrap();
    assert!(p.power.idle());
    s.run(c.start(&s, &mut p.services(), &boot)).unwrap();
    let client = open(&s, &mut c, &mut p, 3);
    let ticket = c.submit(&s, client, work()).unwrap();
    assert_eq!(s.run(c.wait(&s)).unwrap().ticket, ticket);
    stop(&s, &mut c, &mut p);
}

#[test]
fn delayed_client_domain_is_released_after_cancellation() {
    for n in 0..2 {
        let s = world();
        let (mut c, mut p) = bring_up(&s);
        p.power.inject(n, PlatformFault::Hold);
        cancel(c.open(&s, &mut p.power, context(2, 9, &[payload(2)])));
        assert_eq!(c.state(), State::Updating);
        assert_eq!(c.clients().count(), 1);
        stop(&s, &mut c, &mut p);
        assert_eq!(c.clients().count(), 0);
    }
}

#[test]
fn partial_peer_change_keeps_the_windows_until_both_processors_halt() {
    for connecting in [true, false] {
        let s = world();
        let (mut c, mut p) = bring_up(&s);
        let a = open(&s, &mut c, &mut p, 1);
        if !connecting {
            s.run(c.connect(&s, &mut p.power, a, 3)).unwrap();
        }
        s.with_device(|m, _| {
            m.control.inject(QueueFaults {
                stall: true,
                ..QueueFaults::default()
            });
        });
        if connecting {
            cancel(c.connect(&s, &mut p.power, a, 3));
        } else {
            cancel(c.disconnect(&s, &mut p.power, a));
        }
        assert_eq!(
            c.link_state(a),
            Ok(if connecting {
                Link::Opening(3)
            } else {
                Link::Closing(3)
            })
        );
        assert_eq!(c.state(), State::Updating);
        assert!(c.pending());
        assert_eq!(c.peer_halted(&s, a), Err(Invalid::State.into()));
        s.run(c.quiesce(&s, &mut p.services())).unwrap();
        assert_eq!(
            s.run(c.release(&s, &mut p.services())),
            Err(Invalid::Busy.into())
        );
        assert!(p.power.attached(Domain::Client(1)));
        c.peer_halted(&s, a).unwrap();
        s.run(c.release(&s, &mut p.services())).unwrap();
        p.end(&s);
    }
}

#[test]
fn crash_and_watchdog_both_require_quiescence_before_domain_release() {
    for watchdog in [false, true] {
        let s = world();
        let (mut c, mut p) = bring_up(&s);
        let a = open(&s, &mut c, &mut p, 1);
        let ticket = c.submit(&s, a, work()).unwrap();
        if watchdog {
            s.with_device(|m, _| {
                m.control.inject(QueueFaults {
                    stall: true,
                    ..QueueFaults::default()
                });
            });
            s.advance(us(210));
            assert!(matches!(
                s.run(c.heartbeat(&s, &mut p.power, &mut [0; 4096])),
                Err(Error::Device(Fault::Watchdog))
            ));
        } else {
            s.with_device(|m, cx| {
                m.control.reverse(
                    cx,
                    Response {
                        sequence: REVERSE | 8,
                        code: 0x8000,
                        value: 4,
                        argument: 0,
                    },
                );
            });
            assert_eq!(c.service(&s, &mut p.power), Err(Fault::Crash(4).into()));
        }
        assert!(c.next_heartbeat().is_none());
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.discard(ticket), Err(Invalid::State.into()));
        s.run(c.quiesce(&s, &mut p.services())).unwrap();
        assert!(p.power.attached(Domain::Client(1)));
        assert_eq!(c.discard(ticket), Ok(a));
        stop(&s, &mut c, &mut p);
    }
}
