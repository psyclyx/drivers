//! Packet identity, lifecycle, retry and late completion contracts.
mod common;
use common::{LAB, OPEN, Pool, S, T, basic, cfg, host, ops, sink};
use hw::time::us;
use q6::lsm::opcode as op;
use q6listen::{Command, Completion, Controller, Error, Fault, Invalid, State, Step, Wait};
use q6listen_model::{Fault as Inject, Model, Port};
#[test]
fn timed_out_or_cancelled_command_can_finish_without_resubmission() {
    for cancel in [false, true] {
        let s = host();
        let mut pool = Pool::new(&s);
        let mut c = pool.start(&s, cfg());
        s.with_device(|m, _| m.inject(op::MAP, Inject::Hold));
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        let result = s.run_within(
            if cancel { us(80) } else { us(600) },
            client.execute(&s, S, Command::Map(LAB)),
        );
        if cancel {
            assert!(result.is_none());
        } else {
            assert!(matches!(
                result,
                Some(Err(Error::Timeout {
                    waiting_for: Wait::Reply,
                    ..
                }))
            ));
        }
        assert_eq!(client.controller().pending().unwrap().opcode, op::MAP);
        assert!(client.controller().window(LAB).unwrap().assigned());
        assert_eq!(
            client.try_submit(&s, T, OPEN),
            Err(Error::Invalid(Invalid::Busy))
        );
        s.with_device(|m, _| {
            assert_eq!(m.link.held(), 1);
            m.link.release(0);
        });
        assert!(matches!(
            s.run(client.finish(&s)),
            Ok(Completion::Mapped(_))
        ));
        assert_eq!(ops(&s), [op::MAP]);
        s.run(client.shutdown(&s, S)).unwrap();
    }
}
#[test]
fn response_must_match_service_ports_opcode_and_token() {
    let s = host();
    let mut scratch = [0; 128];
    let mut c = basic(&s, &mut scratch);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    assert!(client.try_submit(&s, S, OPEN).unwrap());
    s.with_device(|m, _| {
        let ack = m.link.pop().unwrap();
        for index in [4, 5, 6, 8, 9, 10, 12, 14, 20] {
            let mut bad = ack.clone();
            bad[index] ^= 1;
            m.link.push(&bad);
        }
        m.link.push(&ack);
    });
    for _ in 0..9 {
        assert_eq!(client.step(&s), Ok(Step::Progress));
        assert!(!client.controller().stream(S).open());
    }
    assert_eq!(client.step(&s), Ok(Step::Complete(Completion::Done)));
    assert!(client.controller().pending().is_none());
    s.run(client.shutdown(&s, S)).unwrap();
}
#[test]
fn stalls_before_publication_can_be_retried() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.start(&s, cfg());
    s.with_device(|m, _| m.link.busy = 100);
    assert!(matches!(
        s.run(
            c.bind(&mut Port(&s), sink)
                .execute(&s, S, Command::Map(LAB))
        ),
        Err(Error::Timeout {
            waiting_for: Wait::Space,
            ..
        })
    ));
    assert!(!c.window(LAB).unwrap().assigned());
    assert!(c.pending().is_none());
    s.with_device(|m, _| {
        m.link.busy = 2;
        m.link.delay = 1;
        m.link.accepted = true;
        m.inject(op::MAP, Inject::Stale);
    });
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        assert!(matches!(
            client.execute(&s, S, Command::Map(LAB)).await,
            Ok(Completion::Mapped(_))
        ));
        client.shutdown(&s, S).await.unwrap();
    });
    assert_eq!(ops(&s), [op::MAP, op::UNMAP]);
}
#[test]
fn reset_event_unexpected_lengths_and_removed_service_fail_closed() {
    for failure in 0..4 {
        let s = host();
        let mut pool = Pool::new(&s);
        let mut c = pool.capture(&s);
        s.with_device(|m, _| match failure {
            0 => m.event(S, apr::RESET_EVENTS, &[]),
            1 => m.event(S, op::DETECTION_V2, &[1, 8, 4]),
            2 => m.link.push(&[1, 2, 3]),
            _ => m.link.vanish(),
        });
        let err = c.bind(&mut Port(&s), sink).step(&s).unwrap_err();
        match failure {
            0 => assert_eq!(err, Error::Device(Fault::Reset)),
            1 => assert!(matches!(err, Error::Device(Fault::Payload(_)))),
            2 => assert!(matches!(err, Error::Device(Fault::Envelope(_)))),
            _ => assert_eq!(err, Error::Gone),
        }
        assert_eq!(c.state(), State::Failed);
        let attempts = s.with_device(|m, _| m.link.accesses);
        assert!(c.bind(&mut Port(&s), sink).step(&s).is_err());
        assert_eq!(attempts, s.with_device(|m, _| m.link.accesses));
        assert!(c.local(LAB).is_err());
        s.with_device(|m, _| *m = Model::default());
        c.after_reset(&s);
        assert_eq!(c.state(), State::Stopped);
        assert!(c.local(LAB).is_ok());
    }
}
#[test]
fn controller_rejects_nonidle_resources_after_cancel() {
    let s = host();
    let mut pool = Pool::new(&s);
    {
        let mut c = pool.start(&s, cfg());
        s.with_device(|m, _| m.inject(op::MAP, Inject::Missing));
        assert!(
            c.bind(&mut Port(&s), sink)
                .try_submit(&s, S, Command::Map(LAB))
                .unwrap()
        );
        assert!(c.local(LAB).is_err());
        assert!(c.stop(&s).is_err());
    }
    assert!(Controller::new(cfg(), &mut pool.windows, &mut pool.slots, &mut pool.scratch).is_err());
    s.with_device(|m, _| *m = Model::default());
    Controller::reset_storage(&s, &mut pool.windows, &mut pool.slots);
    assert!(pool.windows[LAB].local().is_ok());
    let mut restarted = pool.start(&s, cfg());
    restarted.stop(&s).unwrap();
}

#[test]
fn stopped_service_quiesces_pending_replies() {
    use q6listen_model::ModelConfig;
    let profile = ModelConfig {
        accepted: true,
        busy: 1,
        ..ModelConfig::default()
    };
    let s = sim::Sim::new(Model::new(profile), sim::DMA_BASE);
    assert_eq!(s.with_device(|m, _| m.config()), profile);
    let mut scratch = [0; 128];
    let mut c = basic(&s, &mut scratch);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    assert!(!client.try_submit(&s, S, OPEN).unwrap());
    assert!(client.try_submit(&s, S, OPEN).unwrap());
    assert!(s.irq_asserted());
    s.with_device(|m, _| {
        assert_eq!(m.config().busy, 0);
        m.vanish();
    });
    assert!(!s.irq_asserted());
    assert_eq!(s.run(client.finish(&s)), Err(Error::Gone));
}
