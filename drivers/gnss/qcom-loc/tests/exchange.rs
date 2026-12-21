//! Command publication, two-phase dispatch, event races and recovery.
mod common;
use common::{LIMITS, active, ignore, pair, ready, session, subscription};
use hw::time::ms;
use qcom_loc::{Controller, Error, Event, Fault, Invalid, State, Step};
use qcom_loc_model::{Mode, Order};
use qmi::{
    loc::{self, fix},
    radio::{Empty, Method},
};

#[test]
fn capabilities_and_discovery() {
    let (s, mut c, mut p) = pair();
    let addr = qcom_loc::address(4).unwrap();
    assert_eq!(addr.id, 16);
    assert_eq!(addr.instance, 4 << 8 | 2);
    assert!(qcom_loc::address(1 << 24).is_none());
    let ops = s
        .run(c.execute(&mut p, &s, loc::SupportedMessages, Empty, &mut ignore))
        .unwrap();
    assert_eq!(ops.supports(loc::Xtra::ID), Some(true));
    assert_eq!(ops.supports(loc::Start::ID), Some(true));
    assert_eq!(ops.supports(0xffff), Some(false));
    let v = s
        .run(c.execute(&mut p, &s, loc::Revision, Empty, &mut ignore))
        .unwrap();
    assert_eq!(v.measurement, Some(b"test".as_slice()));
    assert_eq!(c.state(), State::Attached);
    c.clear().unwrap();
}
#[test]
fn full_ack_ordering() {
    for order in [Order::Normal, Order::Early] {
        let (s, mut c, mut p) = pair();
        p.order = order;
        let req = c
            .begin(
                &s,
                loc::SetMode,
                loc::Mode {
                    mode: 4,
                    interval: None,
                },
            )
            .unwrap();
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Sent));
        assert_eq!(c.pending(), Some(req));
        assert!(c.cancel_unsent(&s).is_err());
        assert!(c.clear().is_err());
        assert!(c.stop(&s).is_err());
        let second = if order == Order::Normal {
            Step::Accepted
        } else {
            Step::Early
        };
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(second));
        assert!(c.complete(&s, loc::SetMode).is_err());
        assert!(c.begin(&s, loc::Start, session()).is_err());
        assert_eq!(c.device().mode(), None);
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Reply));
        let count = p.peer.accesses;
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Reply));
        assert_eq!(p.peer.accesses, count);
        assert!(c.complete(&s, loc::GetMode).is_err());
        c.complete(&s, loc::SetMode).unwrap();
        assert_eq!(c.device().mode(), Some(4));
        assert_eq!(c.pending(), None);
        assert_eq!(p.peer.history, [req]);
        assert!(c.complete(&s, loc::SetMode).is_err());
    }
}
#[test]
fn backpressure_allows_events_but_not_prepublication_completion() {
    let (s, mut c, mut p) = ready();
    p.peer.busy = 3;
    p.post(loc::EngineState, loc::Word { value: 1 }).unwrap();
    p.post(
        loc::Done(loc::GetMode),
        loc::Value {
            status: 0,
            value: Some(5),
        },
    )
    .unwrap();
    c.begin(&s, loc::GetMode, Empty).unwrap();
    assert_eq!(
        c.step(&mut p, &s, &mut |event| assert!(matches!(
            event,
            Event::Power(true)
        ))),
        Ok(Step::Notice)
    );
    assert_eq!(c.device().powered(), Some(true));
    assert_eq!(
        c.step(&mut p, &s, &mut |event| assert!(matches!(
            event,
            Event::Other(_)
        ))),
        Ok(Step::Notice)
    );
    assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Blocked));
    c.cancel_unsent(&s).unwrap();
    assert_eq!(c.device().mode(), None);
    assert_eq!(p.peer.history.len(), 1);
    let mode = s
        .run(c.execute(&mut p, &s, loc::GetMode, Empty, &mut ignore))
        .unwrap();
    assert_eq!(mode.value, Some(1));
    assert_eq!(c.device().mode(), Some(1));
}
#[test]
fn late_indication_after_timeout() {
    let (s, mut c, mut p) = pair();
    p.order = Order::Hold;
    let v = s.run(c.execute(&mut p, &s, loc::GetMode, Empty, &mut ignore));
    assert!(matches!(v, Err(Error::Timeout { .. })));
    assert_eq!(c.pending(), Some(p.peer.history[0]));
    assert_eq!(c.device().mode(), None);
    p.release();
    let v = s
        .run(c.finish(&mut p, &s, loc::GetMode, &mut ignore))
        .unwrap();
    assert_eq!(v.value, Some(1));
    assert_eq!(p.peer.history.len(), 1);
    assert!(
        s.events()
            .iter()
            .any(|v| v.contains("wait Exchange ready after"))
    );
}
#[test]
fn cancellation_after_early_completion_resumes_without_replay() {
    let (s, mut c, mut p) = pair();
    p.peer.next = Mode::Drop;
    let result = s.run_within(
        ms(2),
        c.execute(&mut p, &s, loc::GetMode, Empty, &mut ignore),
    );
    assert!(result.is_none());
    let req = c.pending().unwrap();
    let mut bytes = vec![0; 32];
    let len = loc::GetMode.success(&mut bytes, req, Empty).unwrap();
    bytes.truncate(len);
    p.peer.incoming.push_back(bytes);
    let result = s
        .run(c.finish(&mut p, &s, loc::GetMode, &mut ignore))
        .unwrap();
    assert_eq!(result.value, Some(1));
    assert_eq!(p.peer.history, [req]);
}
#[test]
fn rejection_and_service_failure_are_independent() {
    let (s, mut c, mut p) = ready();
    let now = loc::Word { value: 9 };
    p.peer.next = Mode::Reject(45);
    let result = s.run(c.execute(&mut p, &s, loc::SetNmea, now, &mut ignore));
    assert_eq!(
        result,
        Err(Error::Device(Fault::Status(qmi::Status::failure(45))))
    );
    assert_eq!(c.device().nmea(), None);
    p.peer.service.failure = Some(4);
    let result = s.run(c.execute(&mut p, &s, loc::SetNmea, now, &mut ignore));
    assert_eq!(result, Err(Error::Device(Fault::Completion(4))));
    assert_eq!(c.device().nmea(), None);
    s.run(c.execute(&mut p, &s, loc::SetNmea, now, &mut ignore))
        .unwrap();
    assert_eq!(c.device().nmea(), Some(9));
}
#[test]
fn matched_reply_with_bad_fields_requires_reconciliation() {
    let (s, mut c, mut p) = pair();
    c.begin(&s, loc::GetMode, Empty).unwrap();
    assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Sent));
    assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Accepted));
    // An unexpected mandatory tag after a valid status.
    p.peer.incoming[0][14] = 7;
    assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Reply));
    assert!(matches!(
        c.complete(&s, loc::GetMode),
        Err(Error::Device(Fault::Frame(_)))
    ));
    assert_eq!(c.state(), State::Uncertain);
    assert!(c.begin(&s, loc::GetMode, Empty).is_err());
    c.rebind(&s).unwrap();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.device().mode(), None);
}
#[test]
fn malformed_or_stale_notice_keeps_request() {
    let (s, mut c, mut p) = ready();
    c.begin(&s, loc::GetLock, Empty).unwrap();
    p.peer.incoming.push_back(vec![0]);
    p.post(loc::EngineState, loc::Word { value: 9 }).unwrap();
    p.post(
        loc::Done(loc::GetMode),
        loc::Value {
            status: 0,
            value: None,
        },
    )
    .unwrap();
    assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Sent));
    for _ in 0..2 {
        assert!(matches!(
            c.step(&mut p, &s, &mut ignore),
            Err(Error::Device(Fault::Frame(_)))
        ));
    }
    let mut other = 0;
    let lock = s
        .run(c.finish(&mut p, &s, loc::GetLock, &mut |e| {
            if matches!(e, Event::Other(_)) {
                other += 1;
            }
        }))
        .unwrap();
    assert_eq!(other, 1);
    assert_eq!(lock.value, Some(1));
}
#[test]
fn positions_filter_by_session_and_subscriptions() {
    let (s, mut c, mut p) = active();
    p.post(
        loc::Position,
        fix::Report {
            session: 33,
            ..Default::default()
        },
    )
    .unwrap();
    p.post(loc::NeedPosition, fix::PositionRequest::default())
        .unwrap();
    p.position(fix::Report::default()).unwrap();
    let mut seen = Vec::new();
    for _ in 0..3 {
        c.step(&mut p, &s, &mut |e| {
            seen.push(match e {
                Event::Position(r) => r.session,
                Event::Other(_) => 0,
                _ => 255,
            });
        })
        .unwrap();
    }
    assert_eq!(seen, [0, 0, 19]);
    assert_eq!(c.state(), State::Running);
    assert!(c.stop(&s).is_err());
    assert!(
        c.begin(&s, loc::Stop, fix::Session { session: 33 })
            .is_err()
    );
    s.run(c.execute(
        &mut p,
        &s,
        loc::Stop,
        fix::Session { session: 19 },
        &mut ignore,
    ))
    .unwrap();
    assert_eq!(c.state(), State::Registered);
    c.stop(&s).unwrap();
    assert_eq!(c.device().events(), 0);
    assert_eq!(c.state(), State::Stopped);
    assert!(c.step(&mut p, &s, &mut ignore).is_err());
}
#[test]
fn immediate_single_fix_may_end_before_start_reply() {
    let (s, mut c, mut p) = ready();
    let criteria = fix::Criteria {
        recurrence: None,
        ..session()
    };
    p.post(
        loc::Position,
        fix::Report {
            session: criteria.session,
            status: 0,
            ..Default::default()
        },
    )
    .unwrap();
    let mut events = 0;
    s.run(c.execute(&mut p, &s, loc::Start, criteria, &mut |event| {
        assert!(matches!(event, Event::Position(_)));
        events += 1;
    }))
    .unwrap();
    assert_eq!(events, 1);
    assert_eq!(c.device().session(), None);
    assert_eq!(c.state(), State::Registered);
}
#[test]
fn one_shot_intermediate_then_final() {
    let (s, mut c, mut p) = ready();
    let criteria = fix::Criteria {
        recurrence: Some(loc::SINGLE),
        ..session()
    };
    s.run(c.execute(&mut p, &s, loc::Start, criteria, &mut ignore))
        .unwrap();
    p.position(fix::Report {
        status: loc::IN_PROGRESS,
        ..Default::default()
    })
    .unwrap();
    p.position(fix::Report::default()).unwrap();
    c.step(&mut p, &s, &mut ignore).unwrap();
    assert_eq!(c.state(), State::Running);
    c.step(&mut p, &s, &mut ignore).unwrap();
    assert_eq!(c.state(), State::Registered);
    assert_eq!(c.device().session(), None);
}
#[test]
fn session_ends_before_queued_stop() {
    let (s, mut c, mut p) = active();
    let output = fix::SessionState {
        state: loc::FINISHED,
        session: Some(19),
    };
    p.post(loc::SessionState, output).unwrap();
    p.peer.busy = 1;
    c.begin(&s, loc::Stop, fix::Session { session: 19 })
        .unwrap();
    c.step(&mut p, &s, &mut ignore).unwrap();
    assert_eq!(c.device().session(), None);
    assert_eq!(
        c.step(&mut p, &s, &mut ignore),
        Err(Error::Invalid(Invalid::State))
    );
    c.cancel_unsent(&s).unwrap();
    c.stop(&s).unwrap();
}
#[test]
fn validation_and_buffer_erasure() {
    let (s, mut c, mut p) = pair();
    assert!(Controller::new([0; 20], [0; 32], [0; 24], LIMITS).is_err());
    let mut tx = [9; 10];
    let mut rx = [9; 32];
    let mut completion = [9; 25];
    let mut short = Controller::new(&mut tx[..], &mut rx[..], &mut completion[..], LIMITS).unwrap();
    assert_eq!(
        short.begin(&s, loc::Register, subscription()),
        Err(Error::Invalid(Invalid::Storage))
    );
    let (tx, rx, completion) = short.into_buffers();
    assert!(
        tx.iter()
            .chain(rx.iter())
            .chain(completion.iter())
            .all(|v| *v == 0)
    );
    assert!(
        c.begin(
            &s,
            loc::Start,
            fix::Criteria {
                timeout: Some(250),
                ..session()
            }
        )
        .is_err()
    );
    c.begin(&s, loc::Register, subscription()).unwrap();
    c.step(&mut p, &s, &mut ignore).unwrap();
    p.peer.fault = Some(hw::Kind::Gone);
    assert_eq!(c.step(&mut p, &s, &mut ignore), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.pending(), None);
    c.rebind(&s).unwrap();
    let (tx, rx, completion) = c.into_buffers();
    assert!(
        tx.iter()
            .chain(rx.iter())
            .chain(completion.iter())
            .all(|v| *v == 0)
    );
}

#[test]
fn reboot_between_save_and_commit_discards_the_session() {
    use ipc::qmi::Interrupted;
    use ipc_model::Boot;
    for (before, after) in [(None, Some(0)), (Some(0), None), (Some(u64::MAX), Some(0))] {
        let (s, mut c, port) = pair();
        let mut p = Boot {
            port,
            generation: before,
        };
        s.run(c.execute(&mut p, &s, loc::Register, subscription(), &mut ignore))
            .unwrap();
        p.port
            .post(
                loc::EngineState,
                loc::Word {
                    value: loc::ENGINE_ON,
                },
            )
            .unwrap();
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Notice));
        assert_eq!(c.device().powered(), Some(true));
        let request = c.begin(&s, loc::Start, session()).unwrap();
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Sent));
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Reply));
        assert_eq!(c.device().session(), None);
        let mut fresh = Boot {
            port: qcom_loc_model::Model::default(),
            generation: after,
        };
        fresh
            .port
            .post(
                loc::Position,
                fix::Report {
                    session: 19,
                    ..Default::default()
                },
            )
            .unwrap();
        assert!(matches!(
            s.run(c.finish(&mut fresh, &s, loc::Start, &mut |_| panic!())),
            Err(Error::Gone)
        ));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.device().powered(), None);
        assert_eq!(c.device().session(), None);
        assert_eq!(c.device().events(), 0);
        assert_eq!(c.interruption(), Some(Interrupted::Replied(request)));
        assert!(c.complete(&s, loc::Start).is_err());
        assert_eq!(fresh.port.peer.accesses, 0);
        c.rebind(&s).unwrap();
        assert_eq!(
            c.step(&mut fresh, &s, &mut |e| assert!(matches!(
                e,
                Event::Other(_)
            ))),
            Ok(Step::Notice)
        );
        s.run(c.execute(&mut fresh, &s, loc::Register, subscription(), &mut ignore))
            .unwrap();
        s.run(c.execute(&mut fresh, &s, loc::Start, session(), &mut ignore))
            .unwrap();
        assert_eq!(c.device().session().unwrap().id, 19);
    }
}

#[test]
fn reboot_precedes_position_and_power_delivery_or_cached_session_checks() {
    use ipc_model::Boot;
    for action in 0..3 {
        let (s, mut c, mut p) = active();
        p.post(
            loc::EngineState,
            loc::Word {
                value: loc::ENGINE_ON,
            },
        )
        .unwrap();
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Notice));
        assert_eq!(c.device().powered(), Some(true));
        let mut next = Boot::new(qcom_loc_model::Model::default(), 42);
        if action == 0 {
            next.port
                .post(
                    loc::EngineState,
                    loc::Word {
                        value: loc::ENGINE_OFF,
                    },
                )
                .unwrap();
        } else {
            next.port
                .post(
                    loc::Position,
                    fix::Report {
                        session: 19,
                        ..Default::default()
                    },
                )
                .unwrap();
        }
        if action < 2 {
            assert_eq!(c.step(&mut next, &s, &mut |_| panic!()), Err(Error::Gone));
        } else {
            // A second Start is invalid only on the old running session.
            assert!(matches!(
                s.run(c.execute(&mut next, &s, loc::Start, session(), &mut ignore)),
                Err(Error::Gone)
            ));
        }
        assert_eq!(c.state(), State::Failed);
        assert_eq!(next.port.peer.accesses, 0);
        assert_eq!(c.device().powered(), None);
        assert_eq!(c.device().session(), None);
        assert!(c.interruption().is_none());
    }
}

#[test]
fn checked_state_and_terminal_consumption_validate_new_leases() {
    for check in [true, false] {
        let (s, mut c, mut p) = active();
        p.post(
            loc::EngineState,
            loc::Word {
                value: loc::ENGINE_ON,
            },
        )
        .unwrap();
        assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(Step::Notice));
        assert_eq!(c.checked(&p, &s).unwrap().powered(), Some(true));
        let key = c.begin(&s, loc::GetMode, Empty).unwrap();
        for expected in [Step::Sent, Step::Accepted, Step::Reply] {
            assert_eq!(c.step(&mut p, &s, &mut ignore), Ok(expected));
        }
        let next = ipc_model::Boot::new(p, 1);
        let count = next.port.peer.accesses;
        if check {
            assert!(matches!(c.checked(&next, &s), Err(Error::Gone)));
        } else {
            assert!(matches!(
                c.complete_checked(&next, &s, loc::GetMode),
                Err(Error::Gone)
            ));
        }
        assert_eq!(c.state(), State::Failed);
        assert_eq!(next.port.peer.accesses, count);
        assert_eq!(c.interruption(), Some(ipc::qmi::Interrupted::Replied(key)));
        assert_eq!(c.device().session(), None);
        assert_eq!(c.device().powered(), None);
        assert_eq!(c.device().mode(), None);
    }
}
