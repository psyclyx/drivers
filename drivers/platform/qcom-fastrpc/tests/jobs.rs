//! Job scheduling, DMA lifetime and early indications.
mod common;
use common::{attach, close, config, echo, run, setup, span, test, wait};
use fastrpc::{Context, NOTIFY, Reply, service};
use hw::time::{ms, us};
use proptest::prelude::*;
use qcom_fastrpc::{
    Attributes, Config, Create, Domain, Error, Event, Fault, Input, Invalid, Lease, Method,
    Operation, Output, Phase, Process, Protocol, Space, State, Value, Wait,
};
use qcom_fastrpc_model::{Fault as Peer, ModelConfig, Port, ReplyMode};

#[test]
fn inline_arrays_and_padding() {
    test(|s, c| {
        attach(s, c);
        let mut input = [0x67; 4100];
        let inputs = [
            Input::Copy(&input),
            Input::Copy(b"second"),
            Input::Copy(&[]),
        ];
        let outputs = [Output::Copy(4101), Output::Copy(0), Output::Copy(5)];
        assert_eq!(
            c.begin(
                1,
                1,
                Operation::Invoke(Method::new(33, 3, &inputs, &outputs))
            ),
            Err(Error::Invalid(Invalid::Space))
        );
        let outputs = [Output::Copy(15), Output::Copy(0), Output::Copy(2)];
        let t = c
            .begin(
                1,
                1,
                Operation::Invoke(Method::new(33, 3, &inputs, &outputs)),
            )
            .unwrap();
        input.fill(0x22);
        assert!(c.output(t, 0, &mut [0; 15]).is_err());
        assert_eq!(wait(s, c, t), Value::Done);
        let mut out = [0x12; 16];
        assert_eq!(c.output(t, 0, &mut out), Ok(15));
        assert_eq!(out[15], 0x12);
        assert_eq!(out[..15], [0x67; 15]);
        assert!(c.output(t, 0, &mut [0; 14]).is_err());
        assert_eq!(c.output(t, 1, &mut []), Ok(0));
        assert_eq!(c.output(t, 2, &mut out), Ok(2));
        assert_eq!(
            c.output(t, usize::MAX, &mut out),
            Err(Error::Invalid(Invalid::Argument))
        );
        s.with_device(|m, _| {
            let record = &m.history[1];
            assert_eq!(record.message.payload.size(), 4096);
            for b in &record.records {
                assert_eq!(b.argument().offset() % 128, 0);
            }
            assert_eq!(record.inputs[0], [0x67; 4100]);
            assert_eq!(record.inputs[1], b"second");
            assert_eq!(record.records[0].page().unwrap().size(), 8192);
        });
        c.retire(t).unwrap();
        close(s, c);
    });
}
#[test]
fn shared_subranges_alias_in_one_call() {
    setup(
        config(),
        ModelConfig {
            space: Space::Bank(4),
            ..ModelConfig::default()
        },
        4096,
        |s, c| {
            attach(s, c);
            c.write(s, 0, 4094, b"abcdefg").unwrap();
            let inputs = [Input::Shared(span(0, 4094, 7))];
            let outputs = [Output::Shared(span(0, 4096, 7))];
            let op = Operation::Invoke(Method::new(33, 6, &inputs, &outputs));
            let t = c.begin(1, 1, op).unwrap();
            assert_eq!(c.begin(2, 2, op), Err(Error::Invalid(Invalid::Busy)));
            assert!(c.write(s, 0, 0, b"no").is_err());
            wait(s, c, t);
            let mut out = [0; 7];
            c.output(t, 0, &mut out).unwrap();
            assert_eq!(&out, b"abcdefg");
            assert!(c.read(s, 0, 0, &mut out).is_err());
            s.with_device(|m, _| {
                let r = &m.history[1];
                assert_eq!(r.records[0].page().unwrap().size(), 8192);
                assert_eq!(r.records[1].page().unwrap().size(), 4096);
                assert_eq!(r.records[1].page().unwrap().address() >> 32, 4);
            });
            c.retire(t).unwrap();
            let mut full = [0; 9];
            c.read(s, 0, 4094, &mut full).unwrap();
            assert_eq!(&full, b"ababcdefg");
            close(s, c);
        },
    );
}
#[test]
fn dma_handles_return_automatically() {
    test(|s, c| {
        attach(s, c);
        c.write(s, 0, 4100, b"fast").unwrap();
        let t = c
            .begin(
                2,
                5,
                Operation::Invoke(Method {
                    input_handles: &[span(0, 4100, 4)],
                    output_handles: &[span(1, 1, 4)],
                    ..Method::new(9, 0, &[], &[])
                }),
            )
            .unwrap();
        assert_eq!(c.region(0), Ok((Lease::Free, true, false)));
        c.try_send(&mut Port(s), s, t).unwrap();
        assert_eq!(c.region(0), Ok((Lease::Free, true, true)));
        wait(s, c, t);
        assert_eq!(c.region(0), Ok((Lease::Free, true, false)));
        c.retire(t).unwrap();
        let mut out = [0; 4];
        c.read(s, 1, 1, &mut out).unwrap();
        assert_eq!(&out, b"fast");
        close(s, c);
    });
}
#[test]
fn retained_dma_requires_descriptor_or_release() {
    test(|s, c| {
        attach(s, c);
        s.with_device(|m, _| m.config.retain = true);
        let handles = [span(1, 3, 4)];
        let op = Operation::Invoke(Method {
            output_handles: &handles,
            ..Method::new(9, 0, &[Input::Copy(b"ping")], &[])
        });
        run(s, c, 1, op);
        assert_eq!(c.region(1), Ok((Lease::Free, false, true)));
        assert!(c.begin(2, 6, op).is_err());
        assert!(c.write(s, 1, 0, &[1]).is_err());
        s.with_device(|m, _| m.releases = vec![9]);
        let t = echo(c, 2, b"ack");
        wait(s, c, t);
        c.retire(t).unwrap();
        let mut bytes = [0; 4];
        c.read(s, 1, 3, &mut bytes).unwrap();
        assert_eq!(&bytes, b"ping");
        run(s, c, 1, op);
        close(s, c);
        assert_eq!(c.region(1), Ok((Lease::Free, false, false)));
    });
}
#[test]
fn bad_input_cannot_own_any_region() {
    test(|s, c| {
        attach(s, c);
        for handle in [service::PROCESS, service::UTILITIES] {
            assert_eq!(
                c.begin(0, 1, Operation::Invoke(Method::new(handle, 0, &[], &[]))),
                Err(Error::Invalid(Invalid::Authority))
            );
        }
        let mut bad = |x| {
            c.begin(
                0,
                1,
                Operation::Invoke(Method::new(33, 1, &[Input::Shared(x)], &[])),
            )
        };
        for span in [
            span(0, 0, 0),
            span(0, 8191, 2),
            span(0, usize::MAX, 2),
            span(3, 0, 4),
            span(7, 0, 4),
        ] {
            assert!(bad(span).is_err());
        }
        assert!(
            c.begin(
                0,
                1,
                Operation::Invoke(Method {
                    input_handles: &[span(2, 0, 2)],
                    ..Method::new(33, 2, &[], &[])
                })
            )
            .is_err()
        );
        assert!(
            c.begin(
                0,
                1,
                Operation::Invoke(Method::new(33, 0, &[Input::Copy(&[]); 33], &[]))
            )
            .is_err()
        );
        assert!(
            c.begin(
                0,
                1,
                Operation::Invoke(Method::new(33, 0, &[Input::Copy(&[]); 256], &[]))
            )
            .is_err()
        );
        assert!(
            c.begin(0, 1, Operation::Invoke(Method::new(33, 32, &[], &[])))
                .is_err()
        );
        assert!(c.begin(0, fastrpc::SESSION, Operation::Release).is_err());
        assert_eq!(
            c.write(s, 0, usize::MAX, &[1]),
            Err(Error::Invalid(Invalid::Range))
        );
        assert_eq!(c.read(s, 0, 8192, &mut []), Ok(()));
        assert_eq!(c.slot(0), Ok(None));
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        assert_eq!(s.with_device(|m, _| m.history.len()), 1);
        close(s, c);
    });
}
#[test]
fn unsubmitted_cancel_and_stale_context() {
    test(|s, c| {
        attach(s, c);
        let inputs = [Input::Shared(span(1, 0, 1))];
        let t = c
            .begin(0, 9, Operation::Invoke(Method::new(33, 0, &inputs, &[])))
            .unwrap();
        assert_eq!(c.phase(t), Ok(Phase::Queued));
        assert!(c.retire(t).is_err());
        assert!(c.begin(0, 9, Operation::Release).is_err());
        c.cancel(t).unwrap();
        assert_eq!(c.region(1), Ok((Lease::Free, false, false)));
        assert!(c.phase(t).is_err());
        assert!(c.cancel(t).is_err());
        let next = echo(c, 0, b"new");
        assert_ne!(t, next);
        s.with_device(|m, _| m.post(Reply::normal(t.context(), -1)));
        assert_eq!(c.poll(&mut Port(s), s), Ok(Event::Stale(t.context())));
        assert_eq!(c.phase(next), Ok(Phase::Queued));
        wait(s, c, next);
        c.retire(next).unwrap();
        close(s, c);
    });
}
#[test]
fn independent_slots_complete_out_of_order() {
    setup(
        Config {
            pending: 2,
            ..config()
        },
        ModelConfig::default(),
        4096,
        |s, c| {
            attach(s, c);
            let t = echo(c, 2, b"second");
            let method = Method {
                asynchronous: true,
                attributes: 2,
                ..Method::new(5, 1, &[], &[])
            };
            let first = c.begin(1, 6, Operation::Invoke(method)).unwrap();
            assert_eq!(
                c.begin(0, 7, Operation::Invoke(method)),
                Err(Error::Invalid(Invalid::Busy))
            );
            assert!(first.context().asynchronous());
            let mut port = Port(s);
            assert!(c.try_send(&mut port, s, first).unwrap());
            assert!(c.try_send(&mut port, s, t).unwrap());
            assert!(c.try_send(&mut port, s, t).is_err());
            assert!(c.cancel(t).is_err());
            s.with_device(|m, _| m.queue.swap(0, 1));
            let mut events = Vec::new();
            let done = s
                .run(c.wait_with(&mut port, s, first, |e| events.push(e)))
                .unwrap();
            assert!(
                matches!(events.as_slice(),[Event::Complete(second),Event::Complete(_)]if second.ticket==t)
            );
            assert_eq!(done.ticket, first);
            assert_eq!(c.phase(t), Ok(Phase::Complete));
            assert!(c.begin(0, 1, Operation::Release).is_err());
            let mut b = [0; 6];
            assert_eq!(c.output(t, 0, &mut b), Ok(6));
            assert_eq!(&b, b"second");
            c.retire(first).unwrap();
            c.retire(t).unwrap();
            close(s, c);
        },
    );
}
#[test]
fn unsolicited_stale_and_early_replies() {
    for replies in [ReplyMode::Wake(44), ReplyMode::EarlyFinal, ReplyMode::Early] {
        setup(
            config(),
            ModelConfig {
                replies,
                busy: 2,
                latency: 1,
                ..ModelConfig::default()
            },
            4096,
            |s, c| {
                attach(s, c);
                let t = echo(c, 0, b"reply");
                s.with_device(|m, _| {
                    m.post(Reply::normal(Context::from_raw(NOTIFY), 17));
                    m.inject(Peer::Stale);
                });
                let mut events = Vec::new();
                let result = s
                    .run(c.wait_with(&mut Port(s), s, t, |ev| {
                        if ev != Event::Idle {
                            events.push(ev);
                        }
                    }))
                    .unwrap();
                assert_eq!(events[0], Event::Notification(17));
                assert!(matches!(events[1], Event::Stale(_)));
                if replies == ReplyMode::Wake(44) {
                    assert_eq!(events[2], Event::Wake(t, 44));
                    assert_eq!(c.early_wake(t), Ok(Some(44)));
                } else {
                    assert_eq!(events[2], Event::Early(t));
                }
                assert_eq!(events[3], Event::Complete(result));
                c.retire(t).unwrap();
                close(s, c);
            },
        );
    }
}
#[test]
fn send_deadline_and_cancellation_before_publish() {
    test(|s, c| {
        s.with_device(|m, _| m.config.busy = 1000);
        let t = c.begin(0, 4, Operation::Attach(Domain::Root)).unwrap();
        assert!(s.run_within(us(5), c.wait(&mut Port(s), s, t)).is_none());
        assert_eq!(c.phase(t), Ok(Phase::Queued));
        let err = s.run_within(ms(3), c.wait(&mut Port(s), s, t)).unwrap();
        assert!(matches!(
            err,
            Err(Error::Timeout {
                waiting_for: Wait::Send,
                ..
            })
        ));
        c.cancel(t).unwrap();
        assert_eq!(s.with_device(|m, _| m.history.len()), 0);
        c.stop(s).unwrap();
    });
}
#[test]
fn dropped_and_timed_out_wait_resume_without_republish() {
    test(|s, c| {
        attach(s, c);
        let t = echo(c, 0, b"once");
        s.with_device(|m, _| m.inject(Peer::Missing));
        assert!(s.run_within(us(5), c.wait(&mut Port(s), s, t)).is_none());
        assert_eq!(c.phase(t), Ok(Phase::Sent));
        assert!(c.cancel(t).is_err());
        let r = s.run_within(ms(3), c.wait(&mut Port(s), s, t)).unwrap();
        assert!(matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Reply,
                ..
            })
        ));
        s.with_device(|m, _| m.post(Reply::normal(t.context(), 0)));
        wait(s, c, t);
        assert_eq!(s.with_device(|m, _| m.history.len()), 2);
        c.retire(t).unwrap();
        close(s, c);
    });
}
#[test]
fn malformed_completions_pin_dma_until_reset() {
    for fault in [
        Peer::Page,
        Peer::Argument,
        Peer::Length,
        Peer::Release,
        Peer::Duplicate,
    ] {
        test(|s, c| {
            attach(s, c);
            let t = c
                .begin(
                    0,
                    9,
                    Operation::Invoke(Method {
                        input_handles: &[span(0, 0, 1)],
                        ..Method::new(5, 1, &[], &[])
                    }),
                )
                .unwrap();
            s.with_device(|m, _| m.inject(fault));
            let result = s.run(c.wait(&mut Port(s), s, t));
            match fault {
                Peer::Page | Peer::Argument => {
                    assert_eq!(result, Err(Error::Device(Fault::Metadata)));
                }
                Peer::Length => assert!(matches!(result, Err(Error::Device(Fault::Wire(_))))),
                _ => assert_eq!(result, Err(Error::Device(Fault::Release))),
            }
            assert_eq!(c.state(), State::Failed);
            assert_eq!(c.region(0), Ok((Lease::Free, true, true)));
            assert!(c.retire(t).is_err());
            c.after_reset(s);
            assert_eq!(c.domain(0), Ok(None));
            assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
            assert_eq!(c.slot(0), Ok(None));
        });
    }
}
proptest! {
 #[test]
 fn echoed_bytes_and_private_limits(value in proptest::collection::vec(any::<u8>(),0..256), offset in 0usize..8193){
 test(|s,c|{
 attach(s,c);
 let ok=offset+value.len()<=8192;
 assert_eq!(c.write(s,0,offset,&value).is_ok(),ok);
 let t=echo(c,0,&value);
 wait(s,c,t);
 let mut dst=vec![0xff;value.len()+1];
 assert_eq!(c.output(t,0,&mut dst),Ok(value.len()));
 assert_eq!(dst.pop(),Some(0xff));
 assert_eq!(value,dst);
 c.retire(t).unwrap();
 close(s,c);
 });
 }
}
/// The dsp-kernel protocol of the SM8850.
#[test]
fn modern_signals_and_process_states() {
    setup(
        Config {
            protocol: Protocol::Modern,
            ..config()
        },
        ModelConfig {
            space: Space::Wide(13),
            ..ModelConfig::default()
        },
        5 * 1024 * 1024,
        |s, c| {
            let port = &mut Port(s);
            // Only a user process has signals.
            assert_eq!(
                c.try_signal(port, s, 0, 1),
                Err(Error::Invalid(Invalid::Argument))
            );
            let create = Create {
                name: b"synthetic\0",
                image: Input::Copy(b"image"),
                heap: 2,
                attributes: Attributes::CRC,
                signature: 3,
            };
            run(s, c, 0, Operation::Create(create));
            s.with_device(|m, _| {
                let r = &m.history[0];
                assert_eq!((r.method(), r.inputs.len()), (7, 4));
                assert_eq!(r.message.payload.address() >> 56, 13);
            });
            assert_eq!(c.try_signal(port, s, 0, 1023), Ok(true));
            for (session, n) in [(0, 1024), (1, 0)] {
                assert_eq!(
                    c.try_signal(port, s, session, n),
                    Err(Error::Invalid(Invalid::Argument))
                );
            }
            assert!(c.try_signal(port, s, 2, 0).is_err());
            s.with_device(|m, _| {
                assert_eq!(m.signals, [(91, 1023)]);
                m.queue.push_back(fastrpc::signal(91, 5).to_vec());
                // One the host has not.
                m.queue.push_back(fastrpc::signal(7, 5000).to_vec());
                for kind in [4u8, 9] {
                    let mut raw = vec![0; 24];
                    raw[..8].copy_from_slice(&NOTIFY.to_le_bytes());
                    raw[8] = kind;
                    raw[12] = 91;
                    raw[16] = 3;
                    m.queue.push_back(raw);
                }
            });
            for event in [
                Event::Signal(91, 5),
                Event::Signal(7, 5000),
                Event::Process(91, Process::Exception),
                Event::Notification(9),
                Event::Idle,
            ] {
                assert_eq!(c.poll(port, s), Ok(event));
            }
            assert_eq!(wait_echo(s, c), *b"still here");
            close(s, c);
        },
    );
}
fn wait_echo(s: &common::Host, c: &mut common::Client<'_, '_>) -> [u8; 10] {
    let t = echo(c, 0, b"still here");
    wait(s, c, t);
    let mut out = [0; 10];
    c.output(t, 0, &mut out).unwrap();
    c.retire(t).unwrap();
    out
}
#[test]
fn older_protocols_have_no_signals() {
    test(|s, c| {
        assert!(matches!(
            c.try_signal(&mut Port(s), s, 0, 1),
            Err(Error::Unsupported(_))
        ));
        s.with_device(|m, _| m.queue.push_back(vec![0; 8]));
        assert_eq!(
            c.poll(&mut Port(s), s),
            Err(Error::Device(Fault::Wire(fastrpc::Error::Length)))
        );
    });
}
