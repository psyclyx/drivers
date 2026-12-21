//! Remote process services and retained memory.
mod common;
use common::{attach, close, config, echo, run, setup, span, test, wait};
use qcom_fastrpc::{
    Attributes, Config, Create, Domain, Error, Fault, Input, Invalid, Lease, Mapping, Mode,
    Operation, Pages, Space, State, Unsupported, Value,
};
use qcom_fastrpc_model::{Fault as Peer, ModelConfig, Port, ReplyMode};
#[test]
fn utilities() {
    test(|s, c| {
        s.with_device(|m, _| m.capabilities = vec![7, 8, 30, 0, 3]);
        assert_eq!(
            run(s, c, 0, Operation::CpuInfo(0x1234_9876_4321)),
            Value::Done
        );
        s.with_device(|m, _| assert_eq!(m.cpu_info, Some(0x1234_9876_4321)));
        let t = c.begin(0, 0, Operation::Capabilities(7)).unwrap();
        assert_eq!(wait(s, c, t), Value::Capabilities(7));
        assert_eq!(c.capability(t, 1), Ok(7));
        assert_eq!(c.capability(t, 3), Ok(30));
        assert_eq!(c.capability(t, 7), Ok(0));
        assert!(c.capability(t, 8).is_err());
        assert!(c.capability(t, 0).is_err());
        assert!(c.begin(1, 0, Operation::Attach(Domain::Root)).is_err());
        assert_eq!(c.crc(t, 1), Ok(0x1010_0001));
        assert_eq!(c.counter(t, 11), Ok(0x8001_2000_000b));
        assert!(c.crc(t, 2).is_err());
        assert!(c.counter(t, 12).is_err());
        c.retire(t).unwrap();
        assert!(c.capability(t, 1).is_err());
        assert!(c.begin(0, 0, Operation::Capabilities(0)).is_err());
        assert!(c.begin(0, 0, Operation::Capabilities(256)).is_err());
        c.stop(s).unwrap();
    });
}
#[test]
fn process_lifetime() {
    test(|s, c| {
        assert_eq!(c.state(), State::Running);
        assert!(c.start(s).is_err());
        assert!(c.begin(0, 0, Operation::Release).is_err());
        assert!(c.begin(0, 0, Operation::Attach(Domain::User)).is_err());
        assert_eq!(c.domain(0), Ok(None));
        attach(s, c);
        assert!(c.begin(1, 2, Operation::Attach(Domain::Sensors)).is_err());
        assert_eq!(c.stop(s), Err(Error::Invalid(Invalid::Busy)));
        assert_eq!(c.domain(0), Ok(Some(Domain::Root)));
        assert_eq!(
            run(s, c, 3, Operation::Attach(Domain::Sensors)),
            Value::Attached(Domain::Sensors)
        );
        let t = echo(c, 3, b"secondary");
        wait(s, c, t);
        c.retire(t).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.processes.len(), 2);
            assert_eq!(m.history[2].message.thread, 5 | fastrpc::SESSION);
            assert_eq!(m.history[2].message.client, 91);
            assert_eq!(m.history[2].message.context.domain(), Ok(Domain::Sensors));
        });
        run(s, c, 3, Operation::Release);
        close(s, c);
        assert_eq!(c.state(), State::Stopped);
        assert!(c.begin(0, 7, Operation::Attach(Domain::Root)).is_err());
        c.start(s).unwrap();
        assert!(c.slot(4).is_err());
        c.stop(s).unwrap();
    });
}
fn image() -> Create<'static> {
    Create {
        name: b"synthetic\0",
        image: Input::Shared(span(0, 5, 20)),
        heap: 2,
        attributes: Attributes::CRC,
        signature: 3,
    }
}
#[test]
fn dynamic_process_joins_bank_and_returns_heap() {
    setup(
        config(),
        ModelConfig {
            space: Space::Bank(7),
            ..ModelConfig::default()
        },
        3 * 1024 * 1024,
        |s, c| {
            c.write(s, 0, 5, &[0x66; 20]).unwrap();
            let t = c.begin(0, 1, Operation::Create(image())).unwrap();
            assert_eq!(c.region(0), Ok((Lease::Free, true, false)));
            assert_eq!(c.region(2), Ok((Lease::Free, true, false)));
            assert_eq!(wait(s, c, t), Value::Attached(Domain::User));
            c.retire(t).unwrap();
            assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
            assert_eq!(c.region(2), Ok((Lease::Process, false, false)));
            assert_eq!(c.write(s, 2, 0, b"no"), Err(Error::Invalid(Invalid::Busy)));
            s.with_device(|m, _| {
                let r = &m.history[0];
                assert_eq!(r.method(), 7);
                assert_eq!(r.message.payload.address() >> 32, 7);
                assert_eq!(r.inputs.len(), 6);
                assert_eq!(r.inputs[1], image().name);
                assert_eq!(r.inputs[2], [0x66; 20]);
                assert_eq!(r.inputs[4], Attributes::CRC.0.to_le_bytes());
                assert_eq!(r.inputs[5], 3u32.to_le_bytes());
                assert_eq!(r.records[2].page().unwrap().address() >> 32, 7);
            });
            close(s, c);
            assert_eq!(c.region(2), Ok((Lease::Free, false, false)));
        },
    );
}
#[test]
fn invalid_creation_is_local() {
    test(|s, c| {
        for create in [
            image(),
            Create {
                name: b"unterminated",
                ..image()
            },
            Create {
                name: b"a\0b\0",
                ..image()
            },
            Create {
                image: Input::Shared(span(2, 0, 4)),
                ..image()
            },
            Create {
                attributes: Attributes::PRIVILEGED,
                ..image()
            },
            Create { heap: 1, ..image() },
        ] {
            assert!(c.begin(0, 5, Operation::Create(create)).is_err());
        }
        assert!(
            c.begin(
                0,
                5,
                Operation::Static {
                    name: b"",
                    heap: None
                }
            )
            .is_err()
        );
        assert!(
            c.begin(
                0,
                5,
                Operation::Static {
                    name: b"valid",
                    heap: Some(0)
                }
            )
            .is_err()
        );
        assert!(
            c.begin(
                0,
                5,
                Operation::Static {
                    name: b"valid",
                    heap: Some(3)
                }
            )
            .is_err()
        );
        assert_eq!(c.region(2), Ok((Lease::Free, false, false)));
        assert_eq!(s.with_device(|m, _| m.accesses), 0);
        c.stop(s).unwrap();
    });
}
#[test]
fn static_heap_retained_until_quiescence() {
    test(|s, c| {
        run(
            s,
            c,
            0,
            Operation::Static {
                name: b"stream",
                heap: Some(2),
            },
        );
        assert_eq!(c.region(2), Ok((Lease::Persistent, false, false)));
        run(s, c, 0, Operation::Release);
        run(
            s,
            c,
            0,
            Operation::Static {
                name: b"stream",
                heap: None,
            },
        );
        run(s, c, 0, Operation::Release);
        assert!(c.stop(s).is_err());
        assert_eq!(c.region(2), Ok((Lease::Persistent, false, false)));
        c.after_reset(s);
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(c.region(2), Ok((Lease::Free, false, false)));
    });
}
fn map(mapping: Mapping) -> Operation<'static> {
    Operation::Map {
        region: 0,
        mapping,
        alias: 0,
    }
}
#[test]
fn mapping_protocols() {
    test(|s, c| {
        attach(s, c);
        for mapping in [
            Mapping::Legacy(Pages::Shared),
            Mapping::Compat(Pages::Add),
            Mapping::Compat(Pages::RemoteHeap),
            Mapping::Compat(Pages::Cached),
            Mapping::Compat(Pages::Persistent),
            Mapping::Memory {
                fd: 8,
                offset: 4096,
                mode: Mode::Static,
            },
            Mapping::Memory {
                fd: 8,
                offset: 0,
                mode: Mode::Deferred,
            },
            Mapping::Memory {
                fd: 8,
                offset: 0,
                mode: Mode::Descriptor,
            },
        ] {
            let Value::Mapped(alias) = run(s, c, 0, map(mapping)) else {
                panic!()
            };
            assert_eq!(
                c.region(0),
                Ok((Lease::Mapped { mapping, alias }, false, false))
            );
            assert_eq!(
                c.descriptor(0, 0, 8).is_ok(),
                matches!(mapping, Mapping::Memory { offset: 0, .. })
            );
            assert!(c.descriptor(0, 0, 9).is_err());
            assert!(c.descriptor(1, 0, 8).is_err());
            assert!(c.begin(0, 8, map(mapping)).is_err());
            assert_eq!(
                c.begin(0, 3, Operation::Release),
                Err(Error::Invalid(Invalid::Busy))
            );
            assert_eq!(run(s, c, 0, Operation::Unmap(0)), Value::Unmapped);
            s.with_device(|m, _| {
                let n = m.history.len();
                assert_eq!(m.history[n - 2].method(), u32::from(mapping.methods().0));
                assert_eq!(m.history[n - 1].method(), u32::from(mapping.methods().1));
                assert!(m.maps.is_empty());
            });
            assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
            assert!(c.descriptor(0, 0, 8).is_err());
        }
        assert!(
            c.begin(
                0,
                0,
                map(Mapping::Memory {
                    fd: 9,
                    offset: 0,
                    mode: Mode::Deferred
                })
            )
            .is_err()
        );
        close(s, c);
    });
}
#[test]
fn protected_release_is_two_phase() {
    test(|s, c| {
        attach(s, c);
        run(s, c, 0, map(Mapping::Compat(Pages::Heap)));
        run(s, c, 0, Operation::Unmap(0));
        assert_eq!(c.region(0), Ok((Lease::Protected, false, false)));
        assert!(c.begin(0, 0, Operation::Release).is_err());
        assert!(c.begin(0, 0, map(Mapping::Compat(Pages::Shared))).is_err());
        assert_eq!(run(s, c, 0, Operation::ReleaseHeap(0)), Value::Heap(1));
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        assert!(c.begin(0, 0, Operation::ReleaseHeap(0)).is_err());
        close(s, c);
    });
}
#[test]
fn mainline_polling() {
    setup(
        Config {
            polling: true,
            ..Config::MAINLINE
        },
        ModelConfig {
            replies: ReplyMode::Poll,
            ..ModelConfig::default()
        },
        4096,
        |s, c| {
            run(
                s,
                c,
                0,
                Operation::Static {
                    name: b"worker",
                    heap: None,
                },
            );
            let t = echo(c, 1, b"echo");
            wait(s, c, t);
            assert_eq!(t.context().slot(fastrpc::Protocol::Mainline), 2);
            assert!(c.counter(t, 0).is_err());
            let mut bytes = [0; 4];
            assert_eq!(c.output(t, 0, &mut bytes), Ok(4));
            assert_eq!(&bytes, b"echo");
            c.retire(t).unwrap();
            assert_eq!(
                c.begin(0, 0, map(Mapping::Legacy(Pages::Shared))),
                Err(Error::Unsupported(Unsupported::Protocol))
            );
            close(s, c);
        },
    );
}
#[test]
fn remote_rejection_requires_retirement() {
    test(|s, c| {
        let t = c.begin(0, 7, Operation::Attach(Domain::Sensors)).unwrap();
        s.with_device(|m, _| m.fault = Some(Peer::Reject(-12)));
        let v = s.run(c.wait(&mut Port(s), s, t)).unwrap();
        assert_eq!(v.result(), Err(Error::Device(Fault::Remote(-12))));
        assert!(c.output(t, 0, &mut []).is_err());
        assert_eq!(c.domain(0), Ok(None));
        assert_eq!(c.retire(t), Ok(v));
        assert_eq!(c.retire(t), Err(Error::Invalid(Invalid::Ticket)));
        attach(s, c);
        close(s, c);
    });
}
#[test]
fn remote_alias_validation() {
    for alias in [0, 0x1000_0008, u64::MAX - 1] {
        test(|s, c| {
            attach(s, c);
            let mapping = Mapping::Legacy(Pages::Shared);
            run(
                s,
                c,
                0,
                Operation::Map {
                    region: 0,
                    mapping,
                    alias: 0x1000_0000,
                },
            );
            s.with_device(|m, _| m.fault = Some(Peer::Alias(alias)));
            let t = c
                .begin(
                    0,
                    7,
                    Operation::Map {
                        region: 1,
                        mapping,
                        alias: 0,
                    },
                )
                .unwrap();
            assert_eq!(
                s.run(c.wait(&mut Port(s), s, t)),
                Err(Error::Device(Fault::Alias))
            );
            assert_eq!(c.state(), State::Failed);
            assert!(c.region(1).unwrap().1);
            c.after_reset(s);
            assert!(!c.region(1).unwrap().1);
        });
    }
}

#[test]
fn descriptor_lent_only_after_retirement() {
    use hw::DmaBuffer;
    test(|s, c| {
        attach(s, c);
        let call = map(Mapping::Memory {
            fd: 8,
            offset: 0,
            mode: Mode::Descriptor,
        });
        let t = c.begin(0, 7, call).unwrap();
        let Value::Mapped(_) = wait(s, c, t) else {
            panic!()
        };
        assert!(c.descriptor(0, 0, 8).is_err());
        c.retire(t).unwrap();
        assert_eq!(c.descriptor(0, 0, 8).unwrap().len(), 8192);
        let t = c.begin(0, 7, Operation::Unmap(0)).unwrap();
        assert!(c.descriptor(0, 0, 8).is_err());
        c.cancel(t).unwrap();
        assert!(c.descriptor(0, 0, 8).is_ok());
        c.after_reset(s);
        assert!(c.descriptor(0, 0, 8).is_err());
    });
}
