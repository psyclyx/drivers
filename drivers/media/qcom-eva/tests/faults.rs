//! Messages that no correct firmware sends, and firmware that fails.
mod common;
use common::{
    Core, answered, bring_up, cfg, clean, frame, next, open, run, session, submit, world,
};
use hw::time::ms;
use qcom_eva::{
    Error, Event, Fault, Feature, Id, Invalid, Kind, Operation as Op, Phase, SCRATCH_WORDS, State,
    Wait, packet::id as code,
};
use qcom_eva_model::{Faults, Model, Port as Provider, Power};
use sim::{Sim, SimMmio};
use vidc_hfi::Error as Wire;

type Eva<'a> = Core<'a, SimMmio<Model>>;
/// Run a test with one open session.
fn with(test: impl AsyncFnOnce(&Sim<Model>, &mut Eva<'_>, Id)) {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    s.run_within(ms(9000), async {
        bring_up(&s, &mut c, &mut power).await.unwrap();
        let id = session(&s, &mut c).await.unwrap();
        test(&s, &mut c, id).await;
        clean(&s);
        let mut provider = Provider {
            sim: &s,
            power: &mut power,
        };
        c.stop(&s, &mut provider).await.unwrap();
        assert!(s.with_device(|m, _| m.unpowered()));
        clean(&s);
    })
    .expect("bounded");
}
fn send(s: &Sim<Model>, words: &[u32]) {
    s.with_device(|m, cx| m.send(cx, words));
}
fn inject(s: &Sim<Model>, faults: Faults) {
    s.with_device(|m, _| m.inject(faults));
}
const fn failed(fault: Fault) -> Event {
    Event::Failed(Error::Device(fault))
}
fn reply(session: Id, job: u64, error: u32) -> [u32; 17] {
    let mut w = [0; 17];
    (w[1], w[2], w[16]) = (Feature::Dmm.reply(), session.raw(), error);
    (w[8], w[9]) = (job as u32, (job >> 32) as u32);
    w
}

#[test]
fn a_failed_session_aborts_without_the_others() {
    with(async |s, c, id| {
        let other = session(s, c).await.unwrap();
        run(s, c, other, Op::Start).await.unwrap();
        run(s, c, id, Op::Start).await.unwrap();
        frame(s, c, id, 0, 1024).unwrap();
        send(s, &[0, code::MSG_EVENT, id.raw(), 2, 0x1001, 0]);
        let fault = Fault::Session(0x1001);
        assert_eq!(next(s, c, id).await, Ok(failed(fault)));
        let i = c.instance_mut(id).unwrap();
        assert_eq!((i.phase(), i.error()), (Phase::Failed, Some(fault.into())));
        // The engine may still write.
        assert_eq!(i.write(s, 0, &[0]), Err(Error::Invalid(Invalid::Busy)));
        for op in [Op::Start, Op::Close, Op::Flush] {
            assert_eq!(c.issue(s, id, op), Err(Error::Invalid(Invalid::State)));
        }
        run(s, c, id, Op::Abort).await.unwrap();
        assert_eq!(c.instance(id).unwrap().in_use(), 0);
        c.unregister(id).unwrap();
        let job = frame(s, c, other, 0, 1024).unwrap();
        answered(s, c, other, job).await.unwrap();
    });
}

#[test]
fn replies_out_of_order_fail_the_session() {
    for (message, words) in [
        (code::MSG_START, 14),
        (code::MSG_SESSION_INIT_DONE, 5),
        (code::MSG_SET_BUFFERS, 15),
        (code::MSG_SESSION_END_DONE, 4),
    ] {
        with(async |s, c, id| {
            let mut w = vec![0; words];
            (w[1], w[2]) = (message, id.raw());
            send(s, &w);
            let event = next(s, c, id).await;
            assert_eq!(event, Ok(failed(Fault::Unexpected(message))));
            // Once is enough.
            send(s, &w);
            assert_eq!(c.poll(s), Ok(None));
            run(s, c, id, Op::Abort).await.unwrap();
        });
    }
}

#[test]
fn short_messages_fail_the_core() {
    for (message, words) in [
        (code::MSG_START, 13),
        (code::MSG_SET_BUFFERS, 14),
        (code::MSG_SESSION_ABORT_DONE, 3),
        (code::MSG_SESSION_INIT_DONE, 4),
        (code::MSG_EVENT, 5),
        (Feature::Ncc.reply(), 16),
    ] {
        with(async |s, c, id| {
            let mut w = vec![0; words];
            (w[1], w[2]) = (message, id.raw());
            send(s, &w);
            let error = Error::Device(Fault::Packet(Wire::Length));
            assert_eq!(c.poll(s), Err(error), "{message:#x}");
            assert_eq!(c.state(), State::Failed);
        });
    }
    for words in [&[7, 1][..], &[12_292]] {
        with(async |s, c, _| {
            assert!(s.with_device(|m, cx| m.post(cx, false, words)));
            assert!(matches!(
                c.poll(s),
                Err(Error::Device(Fault::Packet(_) | Fault::Ring))
            ));
        });
    }
}

#[test]
fn harmless_messages_are_ignored() {
    with(async |s, c, id| {
        for words in [
            // Notices the vendor driver calls not fatal.
            &[0, code::MSG_EVENT, id.raw(), 2, code::ERR_INVALID_SCALE, 0][..],
            &[0, code::MSG_EVENT, id.raw(), 2, code::ERR_UPSCALE, 0],
            &[0, code::MSG_EVENT, id.raw(), 9, 0, 0],
            // Sessions that do not exist.
            &[0, code::MSG_EVENT, 5, 2, 0x1001, 0],
            &[0, code::MSG_SESSION_END_DONE, 5, 0],
            // Unknown and unwanted system messages.
            &[0, 0x0210_1002, 0],
            &[0, 0x0210_100b],
            &[0, code::MSG_PROPERTY_INFO, 2, 0xb],
        ] {
            send(s, words);
            assert_eq!(c.poll(s), Ok(None), "{words:x?}");
        }
        assert_eq!(c.instance(id).unwrap().phase(), Phase::Open);
    });
}

#[test]
fn a_stale_reply_frees_nothing() {
    with(async |s, c, id| {
        run(s, c, id, Op::Start).await.unwrap();
        let job = frame(s, c, id, 0, 1024).unwrap();
        send(s, &reply(id, job.raw() + 1, 0));
        assert!(matches!(next(s, c, id).await, Ok(Event::Reply(r)) if r.job != job));
        assert_eq!(c.instance(id).unwrap().in_use(), 2);
        answered(s, c, id, job).await.unwrap();
        // The same again after the end changes nothing.
        let second = frame(s, c, id, 0, 1024).unwrap();
        send(s, &reply(id, job.raw(), 0));
        next(s, c, id).await.unwrap();
        assert!(c.instance(id).unwrap().outstanding(second));
        answered(s, c, id, second).await.unwrap();
    });
}

#[test]
fn a_frame_error_reaches_the_client() {
    with(async |s, c, id| {
        run(s, c, id, Op::Start).await.unwrap();
        let reject = Some((Feature::Dmm.frame(), 0x100b));
        inject(
            s,
            Faults {
                reject,
                ..Faults::default()
            },
        );
        let job = frame(s, c, id, 0, 1024).unwrap();
        let event = next(s, c, id).await;
        assert!(matches!(event, Ok(Event::Reply(r)) if (r.job, r.error) == (job, 0x100b)));
        assert_eq!(c.instance(id).unwrap().in_use(), 0);
        let job = frame(s, c, id, 0, 1024).unwrap();
        answered(s, c, id, job).await.unwrap();
    });
}

#[test]
fn refused_and_lost_commands_end_the_operation() {
    // The firmware never made this session.
    with(async |s, c, id| {
        run(s, c, id, Op::Close).await.unwrap();
        let reject = Some((code::SYS_SESSION_INIT, 5));
        inject(
            s,
            Faults {
                reject,
                ..Faults::default()
            },
        );
        let error = Error::Device(Fault::Rejected(5));
        assert_eq!(run(s, c, id, Op::Open).await, Err(error));
        let i = c.instance(id).unwrap();
        assert_eq!((i.phase(), i.error()), (Phase::Closed, Some(error)));
        run(s, c, id, Op::Open).await.unwrap();
    });
    for refused in [code::SET_BUFFERS, code::START] {
        with(async |s, c, id| {
            run(s, c, id, Op::Close).await.unwrap();
            let reject = Some((refused, 0x1009));
            inject(
                s,
                Faults {
                    reject,
                    ..Faults::default()
                },
            );
            let mut result = run(s, c, id, Op::Open).await;
            if result.is_ok() {
                result = run(s, c, id, Op::Start).await;
            }
            assert_eq!(result, Err(Error::Device(Fault::Rejected(0x1009))));
            assert_eq!(c.instance(id).unwrap().phase(), Phase::Failed);
            run(s, c, id, Op::Abort).await.unwrap();
        });
    }
    with(async |s, c, id| {
        let drop = Some(code::RELEASE_BUFFERS);
        inject(
            s,
            Faults {
                drop,
                ..Faults::default()
            },
        );
        let error = run(s, c, id, Op::Close).await.unwrap_err();
        assert_eq!(common::waited(&error), Some(Wait::Command));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(
            frame(s, c, id, 0, 1024),
            Err(Error::Invalid(Invalid::State))
        );
    });
}

#[test]
fn core_failures_stop_everything() {
    with(async |s, c, _| {
        send(s, &[0, code::MSG_EVENT, 0, 1, 0x14, 0]);
        let error = Error::Device(Fault::System(0x14));
        assert_eq!(c.poll(s), Err(error));
        assert_eq!((c.state(), c.last_error()), (State::Failed, Some(error)));
    });
    with(async |s, c, id| {
        send(s, &reply(id, 0x300, code::ERR_HANG));
        assert_eq!(c.poll(s), Err(Error::Device(Fault::Hang)));
    });
    with(async |s, c, _| {
        s.with_device(|m, cx| m.watchdog(cx, b"stack overflow"));
        let irq = c.irq_handle().take_irq().unwrap().unwrap();
        assert_eq!(c.on_irq(s, irq), Err(Error::Device(Fault::Watchdog)));
        let mut text = [0; 32];
        let n = c.failure_reason(s, &mut text).unwrap();
        assert_eq!(&text[..n], b"stack overflow");
    });
    for bit in [1 << 5, 1 << 6] {
        with(async |s, c, _| {
            s.with_device(|m, _| m.raise(bit));
            assert_eq!(c.poll(s), Err(Error::Device(Fault::Bus(bit))));
        });
    }
}

#[test]
fn log_lines_need_no_interrupt() {
    with(async |s, c, _| {
        assert!(s.with_device(|m, cx| m.say(cx, "\nfirst line")));
        let mut text = [0; 6];
        assert_eq!(c.log(s, &mut text), Ok(Some(11)));
        assert_eq!(&text, b"\nfirst");
        assert_eq!(c.log(s, &mut text), Ok(None));
    });
}

#[test]
fn a_lost_interrupt_is_found_by_polling() {
    with(async |s, c, id| {
        inject(
            s,
            Faults {
                mute: true,
                ..Faults::default()
            },
        );
        run(s, c, id, Op::Start).await.unwrap();
    });
}

#[test]
fn a_full_command_queue_loses_nothing() {
    with(async |s, c, id| {
        let kind = Kind::Config(Feature::Gme);
        for round in 0..3 {
            let stall = Faults {
                stall: true,
                ..Faults::default()
            };
            inject(s, stall);
            let mut jobs = std::collections::VecDeque::new();
            let error = loop {
                match submit(s, c, id, kind, &[]) {
                    Ok(job) => jobs.push_back(job),
                    Err(e) => break e,
                }
            };
            assert_eq!(error, Error::Invalid(Invalid::Full));
            // Twenty words per packet.
            assert!((10_200..=10_240).contains(&jobs.len()), "round {round}");
            assert_eq!(submit(s, c, id, kind, &[]), Err(error));
            s.with_device(|m, cx| {
                m.inject(Faults::default());
                m.kick(cx);
            });
            while let Some(job) = jobs.pop_front() {
                answered(s, c, id, job).await.unwrap();
            }
        }
        run(s, c, id, Op::Start).await.unwrap();
    });
}

#[test]
fn an_open_waits_for_queue_space() {
    with(async |s, c, id| {
        run(s, c, id, Op::Close).await.unwrap();
        let other = session(s, c).await.unwrap();
        c.issue(s, id, Op::Open).unwrap();
        // The session exists, but its memory finds a full queue.
        hw::Sleep::sleep(s, ms(1)).await;
        inject(
            s,
            Faults {
                stall: true,
                ..Faults::default()
            },
        );
        while submit(s, c, other, Kind::Config(Feature::Rge), &[]).is_ok() {}
        // One control packet still fits the rest of the queue at most once.
        while c.issue(s, other, Op::Flush).is_ok() {}
        assert_eq!(c.poll(s), Ok(None));
        assert_eq!(c.instance(id).unwrap().phase(), Phase::Opening);
        s.with_device(|m, cx| {
            m.inject(Faults::default());
            m.kick(cx);
        });
        loop {
            let (from, event) = c.wait_next(s).await.unwrap();
            if from == id {
                assert_eq!(event, Event::Complete(Op::Open));
                break;
            }
        }
        assert_eq!(c.instance(id).unwrap().phase(), Phase::Open);
    });
}
