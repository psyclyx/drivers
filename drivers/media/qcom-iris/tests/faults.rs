//! Messages that no correct firmware sends, and firmware that fails.
mod common;
use common::{
    Core, bring_up, cfg, clean, decoder, encoder, feed, header, instance, next, offer, open, run,
    world,
};
use hw::time::ms;
use qcom_iris::{
    Codec, Control, Error, Event, Fault, Id, Invalid, Operation as Op, Phase, Port, SCRATCH_WORDS,
    Setup, State, Wait,
};
use qcom_iris_model::{Faults, Item, Model, Port as Provider, Power};
use sim::{Sim, SimMmio};
use vidc_hfi::gen2::id::{command, information, property as p, session_error, system_error};

type Port2<'a> = Core<'a, SimMmio<Model>>;
fn with(setup: Setup, test: impl AsyncFnOnce(&Sim<Model>, &mut Port2<'_>, Id)) {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    s.run_within(ms(5000), async {
        bring_up(&s, &mut c, &mut power).await.unwrap();
        let id = c.register(&mut Some(instance(&s, setup))).unwrap();
        run(&s, &mut c, id, Op::Open).await.unwrap();
        test(&s, &mut c, id).await;
        clean(&s);
        c.stop(
            &s,
            &mut Provider {
                sim: &s,
                power: &mut power,
            },
        )
        .await
        .unwrap();
        assert!(s.with_device(|m, _| m.unpowered()));
        clean(&s);
    })
    .expect("bounded");
}
fn stream() -> Setup {
    Setup::Decode(decoder(Codec::H264))
}
type Raw<'a> = (u32, u32, u32, u32, &'a [u32]);
fn send(s: &Sim<Model>, id: Id, packets: &[Raw<'_>]) {
    s.with_device(|m, cx| m.send(cx, id.raw(), packets));
}
/// Decode one header and one picture, with a second picture under way.
async fn running(s: &Sim<Model>, c: &mut Port2<'_>, id: Id) {
    s.with_device(|m, _| m.script(id.raw(), Item::picture(b"p").header(header(320, 240))));
    run(s, c, id, Op::Start(Port::Input)).await.unwrap();
    feed(s, c, id, 0, b"p", 1).unwrap();
    assert!(matches!(next(s, c, id).await, Ok(Event::Settings(Ok(_)))));
    run(s, c, id, Op::Start(Port::Output)).await.unwrap();
    offer(s, c, id, 0).unwrap();
    offer(s, c, id, 1).unwrap();
    assert!(matches!(next(s, c, id).await, Ok(Event::Input(_))));
    assert!(matches!(next(s, c, id).await, Ok(Event::Output(_))));
}

#[test]
fn a_failed_session_closes_without_the_others() {
    with(stream(), async |s, c, id| {
        let other = c.register(&mut Some(instance(s, stream()))).unwrap();
        run(s, c, other, Op::Open).await.unwrap();
        running(s, c, id).await;
        send(s, id, &[(session_error::FATAL, 4, 0, 0, &[])]);
        let error = Error::Device(Fault::Session(session_error::FATAL));
        assert_eq!(next(s, c, id).await, Ok(Event::Failed(error)));
        assert_eq!(c.instance(id).unwrap().error(), Some(error));
        assert!(offer(s, c, id, 3).is_err());
        assert_eq!(c.unregister(id).err(), Some(Error::Invalid(Invalid::Busy)));
        run(s, c, id, Op::Close).await.unwrap();
        assert_eq!(c.instance(id).unwrap().phase(), Phase::Closed);
        assert_eq!(c.instance(id).unwrap().error(), Some(error));
        c.unregister(id).unwrap();
        running(s, c, other).await;
    });
}

#[test]
fn every_wrong_message_fails_only_its_session() {
    let good = |address: u32| {
        let mut w = [0; 16];
        (w[0], w[2], w[5]) = (2, address, 4096);
        w
    };
    let cases: [(&str, Vec<Raw<'_>>, Fault); 11] = [
        (
            "reply without command",
            vec![(command::START, 1, 0, 1, &[])],
            Fault::Unexpected(command::START),
        ),
        (
            "second reply",
            vec![(command::OPEN, 1, 0, 0, &[])],
            Fault::Unexpected(command::OPEN),
        ),
        (
            "drain mark without drain",
            vec![(information::DRAIN_LAST, 2, 0, 2, &[])],
            Fault::Unexpected(information::DRAIN_LAST),
        ),
        (
            "change mark without change",
            vec![(information::PSC_LAST, 2, 0, 2, &[])],
            Fault::Unexpected(information::PSC_LAST),
        ),
        (
            "refused command",
            vec![(command::PAUSE, 4, 0, 1, &[])],
            Fault::Rejected(command::PAUSE),
        ),
        (
            "short buffer",
            vec![(command::BUFFER, 1, 5, 2, &[2, 0])],
            Fault::Packet(vidc_hfi::Error::Length),
        ),
        (
            "unknown range",
            vec![(0x0900_0000, 1, 0, 0, &[])],
            Fault::Packet(vidc_hfi::Error::Unknown),
        ),
        (
            "property type",
            vec![(p::PICTURE_TYPE, 0, 13, 2, &[1, 2])],
            Fault::Packet(vidc_hfi::Error::Value),
        ),
        (
            "release nobody asked for",
            vec![(
                command::BUFFER,
                1,
                5,
                2,
                &[2, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0],
            )],
            Fault::Lease,
        ),
        (
            "unknown work buffer",
            vec![(
                command::BUFFER,
                1,
                5,
                1,
                &[7, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            )],
            Fault::Lease,
        ),
        (
            "client buffer without side",
            vec![(
                command::BUFFER,
                1,
                5,
                0,
                &[2, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            )],
            Fault::Unexpected(command::BUFFER),
        ),
    ];
    for (name, packets, fault) in cases {
        with(stream(), async |s, c, id| {
            running(s, c, id).await;
            send(s, id, &packets);
            let event = next(s, c, id).await;
            assert_eq!(event, Ok(Event::Failed(fault.into())), "{name}");
            run(s, c, id, Op::Close).await.unwrap();
        });
    }
    // Payload beyond the buffer, wrong slot and wrong address.
    for (index, shift, bytes, dead) in [
        (1, 0, u32::MAX, true),
        (5, 0, 0, false),
        (1, 4096, 0, false),
    ] {
        with(stream(), async |s, c, id| {
            running(s, c, id).await;
            let address = s.with_device(|m, _| {
                let queued = m
                    .seen()
                    .filter(|v| v.code == command::BUFFER && v.words[0] == 2);
                queued.last().unwrap().words[2]
            });
            let mut words = good(address + shift);
            (words[1], words[7]) = (index, bytes);
            send(s, id, &[(command::BUFFER, 1, 5, 2, &words)]);
            if dead {
                let event = next(s, c, id).await;
                assert_eq!(event, Ok(Event::Failed(Fault::Lease.into())));
            } else {
                // Linux ignores a picture nobody queued. Nothing is lost.
                let mut view = c.session(id).unwrap();
                let queued = qcom_iris::Session::frames(&mut view, Port::Output);
                let queued = queued.state().pending();
                assert_eq!(queued.count_ones(), 1);
                assert_eq!(c.poll(s), Ok(None));
            }
        });
    }
}

#[test]
fn harmless_messages_are_ignored() {
    with(stream(), async |s, c, id| {
        running(s, c, id).await;
        send(
            s,
            id,
            &[
                (command::BUFFER, 1, 0, 1, &[]),
                (command::SUBSCRIBE_MODE, 1, 0, 1, &[]),
                (information::VCODEC_RESET, 2, 0, 0, &[]),
                (p::DPB_LIST, 0, 6, 1, &[1, 2, 3, 4]),
                (p::PROFILE, 2, 0, 1, &[]),
            ],
        );
        assert_eq!(c.poll(s), Ok(None));
        s.with_device(|m, cx| m.send(cx, 77, &[(session_error::FATAL, 4, 0, 0, &[])]));
        assert_eq!(c.poll(s), Ok(None));
        assert_eq!(c.state(), State::Running);
    });
}

#[test]
fn a_kept_buffer_fails_the_stop() {
    with(stream(), async |s, c, id| {
        running(s, c, id).await;
        s.with_device(|m, _| {
            m.inject(Faults {
                leak: true,
                ..Faults::default()
            });
        });
        let error = Error::Device(Fault::Lease);
        let mut failed = false;
        let result = c
            .execute(s, id, Op::Stop(Port::Output), |_, e| {
                failed |= e == Event::Failed(error);
            })
            .await;
        assert_eq!((result, failed), (Err(error), true));
    });
}

#[test]
fn a_refused_or_lost_command_ends_the_operation() {
    with(stream(), async |s, c, id| {
        s.with_device(|m, _| {
            m.inject(Faults {
                reject: Some(command::START),
                ..Faults::default()
            });
        });
        let error = Error::Device(Fault::Session(session_error::INVALID_STATE));
        let result = c.execute(s, id, Op::Start(Port::Input), |_, _| {}).await;
        assert_eq!(result, Err(error));
    });
    with(stream(), async |s, c, id| {
        s.with_device(|m, _| {
            m.inject(Faults {
                drop: Some(command::START),
                ..Faults::default()
            });
        });
        let result = c.execute(s, id, Op::Start(Port::Input), |_, _| {}).await;
        assert_eq!(common::waited(&result.unwrap_err()), Some(Wait::Command));
        assert_eq!(c.state(), State::Failed);
    });
}

#[test]
fn core_failures_stop_everything() {
    with(stream(), async |s, c, _| {
        s.with_device(|m, cx| m.send(cx, 0, &[(system_error::NOC, 8, 0, 0, &[])]));
        let error = Error::Device(Fault::System(system_error::NOC));
        assert_eq!(c.poll(s), Err(error));
        assert_eq!((c.state(), c.last_error()), (State::Failed, Some(error)));
    });
    with(stream(), async |s, c, _| {
        s.with_device(|m, cx| m.watchdog(cx, b"stack overflow"));
        assert_eq!(c.poll(s), Err(Error::Device(Fault::Watchdog)));
        let mut text = [0; 32];
        let n = c.failure_reason(s, &mut text).unwrap();
        assert_eq!(&text[..n], b"stack overflow");
    });
    // A message whose size or packet count is wrong.
    for words in [
        &[32, 1, 0, 0, 0, 0, 0, 1][..],
        &[36, 1, 0, 0, 0, 0, 0, 0, 0],
        &[5000],
    ] {
        with(stream(), async |s, c, _| {
            assert!(s.with_device(|m, cx| m.post(cx, false, words)));
            assert!(matches!(
                c.poll(s),
                Err(Error::Device(Fault::Packet(_) | Fault::Ring))
            ));
        });
    }
}

#[test]
fn log_lines_need_no_interrupt() {
    with(stream(), async |s, c, _| {
        assert!(s.with_device(|m, cx| m.say(cx, "\nfirst line")));
        let mut text = [0; 6];
        assert_eq!(c.log(s, &mut text), Ok(Some(11)));
        assert_eq!(&text, b"\nfirst");
        assert_eq!(c.log(s, &mut text), Ok(None));
    });
}

#[test]
fn a_lost_interrupt_is_found_by_polling() {
    with(stream(), async |s, c, id| {
        s.with_device(|m, _| {
            m.inject(Faults {
                mute: true,
                ..Faults::default()
            });
        });
        run(s, c, id, Op::Start(Port::Input)).await.unwrap();
    });
}

#[test]
fn the_command_queue_wraps_and_fills() {
    with(Setup::Encode(encoder(Codec::Hevc)), async |s, c, id| {
        run(s, c, id, Op::Start(Port::Input)).await.unwrap();
        run(s, c, id, Op::Start(Port::Output)).await.unwrap();
        for round in 0..3 {
            s.with_device(|m, _| {
                m.inject(Faults {
                    stall: true,
                    ..Faults::default()
                });
            });
            let mut sent = 0;
            let error = loop {
                match c.control(s, id, Control::Bitrate(1 + sent)) {
                    Ok(()) => sent += 1,
                    Err(e) => break e,
                }
            };
            assert_eq!(error, Error::Invalid(Invalid::Full));
            // Seventeen words per message.
            assert!((11_900..=12_047).contains(&sent), "round {round}: {sent}");
            s.with_device(|m, cx| {
                m.inject(Faults::default());
                m.clear();
                m.kick(cx);
            });
            hw::Sleep::sleep(s, ms(1)).await;
            c.control(s, id, Control::Bitrate(5)).unwrap();
            hw::Sleep::sleep(s, ms(1)).await;
            s.with_device(|m, _| assert_eq!(m.last(id.raw(), p::TOTAL_BITRATE), Some(&[5][..])));
        }
    });
}

#[test]
fn long_streams_wrap_both_queues() {
    with(stream(), async |s, c, id| {
        running(s, c, id).await;
        let mut view = c.session(id).unwrap();
        for port in [Port::Input, Port::Output] {
            let mut frames = qcom_iris::Session::frames(&mut view, port);
            let ticket = frames.state().at(0).unwrap().ticket;
            frames.release(ticket).unwrap();
        }
        // Slot 1 is still queued from the start.
        for n in 0..6000u32 {
            let time = u64::from(n);
            let slot = n % 2;
            feed(s, c, id, 0, &n.to_le_bytes(), time).unwrap();
            offer(s, c, id, slot).unwrap();
            let Ok(Event::Input(input)) = next(s, c, id).await else {
                panic!("no input {n}");
            };
            let Ok(Event::Output(output)) = next(s, c, id).await else {
                panic!("no output {n}");
            };
            assert_eq!(output.tag.time_us, time);
            common::release(c, id, Port::Input, input.ticket);
            common::release(c, id, Port::Output, output.ticket);
        }
    });
}
