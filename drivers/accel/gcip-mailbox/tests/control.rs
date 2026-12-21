//! Kernel commands, reverse notifications, timeouts and cleanup.
mod common;
use common::{alloc, bring_up, cfg, fast, open, world};
use gcip::{
    kci::{self, Assignment, Metrics, Opcode, Request, Response, Status},
    usage::Metric,
};
use gcip_mailbox::{
    Config, Error, Event, Fault, Invalid, Port, State, Unsupported, Wait,
    regs::{callisto as d, rio as t},
};
use gcip_mailbox_model::{Faults, Model, Operation};
use hw::{BusAddr, ByteSource, DmaBuffer, Segment, time::us};

fn reverse(code: u16) -> Response {
    Response {
        sequence: kci::REVERSE + u64::from(code),
        code,
        argument: 2,
        value: 0x0100_0020,
    }
}

#[test]
fn both_contexts_read_real_descriptor_and_queue_bytes() {
    for port in [Port::DspKci, Port::TpuKci] {
        let s = world(port);
        let mut c = bring_up::<_, 1>(&s, s.mmio(), port).unwrap();
        let base = c.mapping().addr;
        if port == Port::DspKci {
            assert_eq!(s.with_device(|m, _| m.reg(d::DESCRIPTOR)), base.0 as u32);
            s.with_bus(|b| {
                assert_eq!(b.read_u64_le(base), base.0 + 64);
                assert_eq!(b.read_u64_le(base.offset(8)), base.0 + 192);
                assert_eq!(b.read_u32_le(base.offset(16)), 3);
                assert_eq!(b.read_u32_le(base.offset(20)), 3);
            });
        } else {
            s.with_device(|m, _| {
                assert_eq!(m.reg(t::COMMAND_LOW), base.0 as u32);
                assert_eq!(m.reg(t::RESPONSE_LOW), base.0 as u32 + 128);
                assert_eq!(m.reg(t::VERSION), 1);
                m.set(t::BOOT, 7);
            });
            assert_eq!(c.boot_stage(), Ok(7));
        }
        for sequence in 1..=8 {
            let r = s
                .run(c.control(&s, Request::Exchange(0), |_| panic!()))
                .unwrap();
            assert_eq!(r.sequence, sequence);
            assert_eq!(r.code, 0);
            assert_eq!(c.firmware_info(&s).unwrap().change, 202);
        }
        let r = s
            .run(c.control(&s, Request::Usage(Metrics::V3), |_| {}))
            .unwrap();
        assert_eq!(r.status(), Some(Status::Ok));
        assert_eq!(c.firmware_info(&s), Err(Invalid::State.into()));
        assert_eq!(c.usage(&s, &mut [0; 8]).unwrap_err(), Invalid::Space.into());
        let mut buffer = [0; 4096];
        let report = c.usage(&s, &mut buffer).unwrap();
        assert_eq!(report.metrics().next(), Some(Metric::Frequency(400_000)));
        c.stop(&s).unwrap();
        s.with_device(|m, _| {
            assert!(!m.enabled());
            assert_eq!(m.violation(), None);
        });
    }
}

#[test]
fn client_and_offload_control_follow_firmware_ownership() {
    let s = world(Port::DspKci);
    let mut c = bring_up::<_, 1>(&s, s.mmio(), Port::DspKci).unwrap();
    let create = Request::Allocate {
        client: 19,
        slice: 2,
        first: true,
        assignment: Assignment::Dsp { cores: 3 },
    };
    let execute = |ctl: &mut common::Core<_, 1>, req| {
        s.run(ctl.control(&s, req, |_| {}))
            .unwrap()
            .status()
            .unwrap()
    };
    assert_eq!(execute(&mut c, create), Status::Ok);
    assert_eq!(execute(&mut c, create), Status::AlreadyExists);
    let link = |link| Request::Offload {
        client: 19,
        peer: 15,
        link,
    };
    assert_eq!(execute(&mut c, link(true)), Status::Ok);
    assert_eq!(execute(&mut c, Request::Release(19)), Status::Precondition);
    s.with_device(|m, _| {
        assert_eq!(m.allocation(19), Some(2));
        assert_eq!(m.linked(19), Some(15));
    });
    assert_eq!(execute(&mut c, link(false)), Status::Ok);
    assert_eq!(execute(&mut c, Request::Release(19)), Status::Ok);
    assert_eq!(
        c.issue(&s, Request::Open(1, None)),
        Err(Unsupported::Port.into())
    );
    c.stop(&s).unwrap();
}

#[test]
fn hardware_masks_and_telemetry_map() {
    let s = world(Port::TpuKci);
    let mut c = bring_up::<_, 1>(&s, s.mmio(), Port::TpuKci).unwrap();
    let d = alloc(&s, 4096);
    let seg = Segment::new(d.bus_addr(), 4096);
    let mask = 7 << 16;
    let detail = kci::Open {
        privilege: 1,
        context: 9,
        first: true,
    };
    s.run(c.control(&s, Request::Open(mask, Some(detail)), |_| {}))
        .unwrap();
    s.run(c.control(&s, Request::Map(kci::Buffer::Log, seg), |_| {}))
        .unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.opened(), mask);
        assert_eq!(m.mapping(Opcode::Log), Some(seg));
        assert_eq!(m.commands()[0].data.u32_at(4), mask * 2 + 1);
    });
    assert_eq!(
        c.issue(&s, Request::Map(kci::Buffer::Log, c.mapping())),
        Err(Invalid::Mapping.into())
    );
    assert_eq!(
        c.issue(
            &s,
            Request::Map(kci::Buffer::Trace, Segment::new(BusAddr(1 << 36), 1))
        ),
        Err(Invalid::Mapping.into())
    );
    s.run(c.control(&s, Request::Close(mask), |_| {})).unwrap();
    assert_eq!(s.with_device(|m, _| m.opened()), 0);
    c.stop(&s).unwrap();
}

#[test]
fn late_completion_survives_timeout_and_cancellation_without_replay() {
    let s = world(Port::TpuKci);
    let mut c = bring_up::<_, 1>(&s, s.mmio(), Port::TpuKci).unwrap();
    s.with_device(|m, _| {
        m.inject(Faults {
            hold: true,
            ..Faults::default()
        });
    });
    let f = c.control(&s, Request::Exchange(0), |_| {});
    assert!(s.run_within(us(10), f).is_none());
    assert_eq!(c.pending().unwrap().opcode, Opcode::Exchange);
    assert_eq!(c.issue(&s, Request::Shutdown), Err(Invalid::Busy.into()));
    assert_eq!(c.stop(&s), Err(Invalid::Busy.into()));
    assert!(matches!(
        s.run(c.finish_control(&s, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    assert_eq!(c.state(), State::Running);
    s.with_device(|m, cx| {
        assert_eq!(m.commands().len(), 1);
        m.inject(Faults::default());
        assert!(m.release(cx, false));
    });
    let r = s.run(c.finish_control(&s, |_| {})).unwrap();
    assert_eq!(r.sequence, 1);
    assert_eq!(c.pending(), None);
    assert_eq!(c.firmware_info(&s).unwrap().timestamp, 57);
    c.stop(&s).unwrap();
}

#[test]
fn deferred_ack_never_redelivers_or_overwrites_a_full_queue() {
    let s = world(Port::DspKci);
    let config = Config {
        timeouts: fast(),
        ..Config::new(Port::DspKci, 1)
    };
    let mut c = open::<_, 1>(&s, s.mmio(), config).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| {
        m.inject(Faults {
            stall: true,
            ..Faults::default()
        });
    });
    c.issue(&s, Request::Throttling(4)).unwrap();
    s.with_device(|m, cx| m.reverse(cx, reverse(3)));
    let mut seen = Vec::new();
    assert!(matches!(
        s.run(c.finish_control(&s, |r| seen.push(r))),
        Err(Error::Timeout { .. })
    ));
    assert!(c.reverse_pending());
    assert_eq!(seen, [reverse(3)]);
    s.with_device(Model::resume);
    let r = s.run(c.finish_control(&s, |r| seen.push(r))).unwrap();
    assert_eq!(seen, [reverse(3)]);
    assert_eq!(r.sequence, 1);
    s.advance(us(100));
    s.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        assert_eq!(m.commands().len(), 2);
        let ack = &m.commands()[1];
        assert_eq!(ack.operation, Operation::Control(Opcode::ReverseAck));
        assert_eq!(ack.sequence, reverse(3).sequence);
    });
    assert!(!c.reverse_pending());
    c.stop(&s).unwrap();
}
#[test]
fn pending_reverse_requires_the_same_sequence_and_routes_by_port() {
    for port in [Port::DspKci, Port::TpuKci] {
        let s = world(port);
        let mut c = bring_up::<_, 1>(&s, s.mmio(), port).unwrap();
        for code in [3, 4, 0x8004, 5, 6, 7, 0x8000, 99] {
            let request = reverse(code);
            s.with_device(|m, cx| m.reverse(cx, request));
            assert_eq!(c.poll(&s), Ok(Some(Event::Reverse(request))));
            assert_eq!(c.complete_reverse(&s, 9), Err(Invalid::Identity.into()));
            assert_eq!(c.issue(&s, Request::Shutdown), Err(Invalid::Busy.into()));
            assert!(c.service(&s, |r| assert_eq!(r, request)).unwrap());
            s.advance(us(20));
            assert!(!c.service(&s, |_| panic!()).unwrap());
        }
        let n = if port == Port::DspKci { 5 } else { 1 };
        assert_eq!(s.with_device(|m, _| m.commands().len()), n);
        c.stop(&s).unwrap();
    }
}
#[test]
fn command_deadline_distinguishes_never_published_from_pending() {
    let s = world(Port::DspKci);
    let config = Config {
        timeouts: fast(),
        ..Config::new(Port::DspKci, 1)
    };
    let mut c = open::<_, 1>(&s, s.mmio(), config).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, cx| {
        m.inject(Faults {
            stall: true,
            ..Faults::default()
        });
        m.reverse(cx, reverse(3));
    });
    c.service(&s, |_| {}).unwrap();
    assert!(matches!(
        s.run(c.control(&s, Request::Shutdown, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Space,
            ..
        })
    ));
    assert_eq!(c.pending(), None);
    s.with_device(Model::resume);
    s.advance(us(25));
    s.run(c.control(&s, Request::Shutdown, |_| {})).unwrap();
    assert_eq!(s.with_device(|m, _| m.commands().len()), 2);
    c.stop(&s).unwrap();
}

#[test]
fn rejection_remains_recoverable_and_data_is_invalidated() {
    let s = world(Port::DspKci);
    let mut c = bring_up::<_, 1>(&s, s.mmio(), Port::DspKci).unwrap();
    s.with_device(|m, _| {
        m.inject(Faults {
            reject: Some((Opcode::Exchange, 12)),
            ..Faults::default()
        });
    });
    let r = s.run(c.control(&s, Request::Exchange(0), |_| {})).unwrap();

    assert_eq!(gcip_mailbox::success(r), Err(Fault::Status(12).into()));
    assert_eq!(c.firmware_info(&s), Err(Invalid::State.into()));
    assert_eq!(c.state(), State::Running);
    assert_eq!(
        s.run(c.control(&s, Request::Exchange(0), |_| {}))
            .unwrap()
            .code,
        0
    );
    c.stop(&s).unwrap();
}

#[test]
fn start_failure_and_corrupt_completion_require_explicit_reset() {
    for port in [Port::DspKci, Port::TpuKci] {
        let s = world(port);
        let mut c = open::<_, 1>(&s, s.mmio(), cfg(port)).unwrap();
        s.with_device(|m, _| {
            m.inject(Faults {
                inactive: true,
                ..Faults::default()
            });
        });
        assert_eq!(c.start(&s), Err(Fault::Readback(0).into()));
        assert_eq!(c.state(), State::Failed);
        c.stop_after_reset(&s).unwrap();
        s.with_device(|m, _| {
            m.inject(Faults {
                sequence: true,
                ..Faults::default()
            });
        });
        c.start(&s).unwrap();
        assert_eq!(
            s.run(c.control(&s, Request::Shutdown, |_| {})),
            Err(Fault::Response.into())
        );
        assert_eq!(c.last_error(), Some(Fault::Response.into()));
        assert!(c.pending().is_some());
        c.stop_after_reset(&s).unwrap();
        c.start(&s).unwrap();
        s.run(c.control(&s, Request::Shutdown, |_| {})).unwrap();
        c.stop(&s).unwrap();
    }
}
