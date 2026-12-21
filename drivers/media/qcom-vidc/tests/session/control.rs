//! Controller and resource sequencing.
use super::*;
use qcom_vidc::{Config, Policy, Trace, Unsupported};
use vidc_hfi::Region;

#[test]
fn cold_start_warm_restart_queues_and_release() {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch).unwrap();
    let mut p = Power::default();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(s.records(), []);
    let id = s.run(c.start(&s, &mut p)).unwrap();
    assert_eq!(c.identity(), Some(id));
    assert_eq!(id.product, s.with_device(|m, _| m.config().product));
    assert_eq!(id.interface, s.with_device(|m, _| m.config().interface));
    assert_eq!(c.state(), State::Running);
    assert_eq!(
        p.calls,
        [
            Step::Bandwidth(8_000_000_000),
            Step::Supplies(true),
            Step::Bridge(0, true),
            Step::Bridge(0, false),
            Step::Bridge(1, true),
            Step::Bridge(1, false),
            Step::Clocks(1_000_000_000),
            Step::Processor(Firmware::Boot),
            Step::Cache(true)
        ]
    );
    assert_eq!(c.version(), None);
    assert_eq!(next(&s, &mut c), Event::Version);
    assert_eq!(&c.version().unwrap()[..4], b"TEST");
    assert_eq!(s.run(c.start(&s, &mut p)), Err(Invalid::State.into()));
    let cmd = s.with_device(|m, _| {
        assert_eq!(m.cache(), Some(1));
        assert_eq!(m.reg(r::INTR_MASK), 8);
        assert_eq!(m.reg(r::SOFT_EN), 1);
        assert_eq!(m.reg(r::QTBL_ADDR), m.reg(r::UC_REGION_ADDR));
        assert_eq!(m.reg(r::UC_REGION_SIZE), 3 * 1024 * 1024);
        assert_eq!(
            m.reg(r::SFR_ADDR),
            m.reg(r::QTBL_ADDR) + transport::SFR as u32
        );
        assert_eq!(
            m.reg(r::MMAP_ADDR),
            m.reg(r::QTBL_ADDR) + transport::QDSS as u32
        );
        m.commands().to_vec()
    });
    assert_eq!(cmd[0].fields, [1]);
    assert_eq!(
        cmd[2].fields,
        [1, vidc_hfi::property::SYS_DEBUG_CONFIG, 3, 3, 0]
    );
    assert_eq!(cmd[4].fields[4], 17);
    assert_eq!(cmd[5].fields, [1, 2, 2, 5, 1024, 2, 32]);
    c.ping(&s, 17).unwrap();
    assert_eq!(c.ping(&s, 91), Err(Invalid::Busy.into()));
    assert_eq!(s.run(c.suspend(&s, &mut p)), Err(Invalid::Busy.into()));
    s.advance(us(50));
    assert!(s.irq_asserted());
    let handle = c.irq_handle();
    let irq = handle.take_irq().unwrap().unwrap();
    assert!(!s.irq_asserted());
    c.on_irq(&s, irq).unwrap();
    assert_eq!(c.drain(&s).unwrap().unwrap().event, Event::Pong(17));
    assert_eq!(c.poll(&s), Ok(None));
    s.run(c.suspend(&s, &mut p)).unwrap();
    assert_eq!(c.vote(), Vote::default());
    assert_eq!(c.state(), State::Sleeping);
    assert_eq!(c.poll(&s), Err(Invalid::State.into()));
    assert_eq!(s.run(c.resume(&s, &mut p)), Ok(id));
    assert_eq!(next(&s, &mut c), Event::Prepared);
    c.ping(&s, 91).unwrap();
    assert_eq!(next(&s, &mut c), Event::Pong(91));
    ended(&s, &mut c, &mut p);
    s.with_device(|m, _| {
        assert_eq!(m.cache(), None);
        assert_eq!(m.reg(r::INTR_MASK), 28);
        assert_eq!(m.reg(r::SOFT_EN), 0);
        assert_eq!(
            m.commands()
                .iter()
                .filter(|v| v.opcode == Opcode::Init)
                .count(),
            1
        );
    });
    assert!(p.calls.ends_with(&[
        Step::Processor(Firmware::Shutdown),
        Step::Cache(false),
        Step::Clocks(0),
        Step::Supplies(false),
        Step::Bandwidth(0)
    ]));
    s.run(c.start(&s, &mut p)).unwrap();
    ended(&s, &mut c, &mut p);
    let b = c.into_buffers();
    assert_eq!(b.buffers.scratch.len(), SCRATCH_WORDS);
    assert_eq!(b.buffers.shared.read_u32_le(4), 456);
}
#[test]
fn invalid_integration_rejected_before_access() {
    let s = world();
    let mut buf = [0u32; SCRATCH_WORDS];
    let region = Trace {
        iova: Region {
            addr: 4096,
            len: 4096,
        },
        physical: 8192,
    };
    let list = [region, region];
    let mut attach = |policy: Config<'_>| {
        let result = Driver::new(
            s.mmio(),
            Buffers {
                shared: alloc(&s, transport::SHARED),
                scratch: &mut buf,
            },
            policy,
        );
        result.err().unwrap()
    };
    assert_eq!(
        attach(Config {
            trace: &list,
            ..cfg()
        }),
        Invalid::Overlap.into()
    );
    assert_eq!(
        attach(Config {
            debug: 0x80,
            ..cfg()
        }),
        Invalid::Config.into()
    );
    assert_eq!(
        attach(Config {
            policy: Policy {
                rates: &[20, 10],
                peak: 1
            },
            ..cfg()
        }),
        Invalid::Rate.into()
    );
    assert_eq!(
        open(&s, s.mmio(), &mut buf[..20]).err().unwrap(),
        Invalid::Capacity.into()
    );
    let b = Buffers {
        shared: alloc(&s, 4096),
        scratch: &mut buf,
    };
    assert_eq!(
        Driver::new(s.mmio(), b, cfg()).err().unwrap(),
        Invalid::Mapping.into()
    );
    assert_eq!(s.records(), []);
}
#[test]
fn wrapper_and_boot_faults_unwind_every_resource() {
    for (product, fault, expected) in [
        (
            Some(17),
            Faults::default(),
            Error::Unsupported(Unsupported::Product(0x5000_0001)),
        ),
        (
            None,
            Faults {
                boot_error: 4,
                ..Faults::default()
            },
            Error::Device(Fault::Boot(4)),
        ),
        (
            None,
            Faults {
                reject: Some((Opcode::Init, Status::SYS_FATAL)),
                ..Faults::default()
            },
            Error::Device(Fault::Firmware(Status::SYS_FATAL)),
        ),
        (
            None,
            Faults {
                boot: true,
                ..Faults::default()
            },
            Error::Timeout {
                waiting_for: Wait::Boot,
                timeout: hw::Timeout::new(cfg().timeouts.boot.limit),
            },
        ),
        (
            None,
            Faults {
                drop: Some(MessageId::Init),
                ..Faults::default()
            },
            Error::Timeout {
                waiting_for: Wait::Init,
                timeout: hw::Timeout::new(cfg().timeouts.response.limit),
            },
        ),
    ] {
        let s = world();
        let mut buf = [0; SCRATCH_WORDS];
        let mut p = Power::default();
        s.with_device(|m, _| m.inject(fault));
        let mut c = Driver::new(
            s.mmio(),
            Buffers {
                shared: alloc(&s, transport::SHARED),
                scratch: &mut buf,
            },
            Config { product, ..cfg() },
        )
        .unwrap();
        assert_eq!(s.run(c.start(&s, &mut p)), Err(expected));
        assert_eq!(c.last_error(), Some(expected));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(p.calls.last(), Some(&Step::Bandwidth(0)));
        ended(&s, &mut c, &mut p);
    }
}
#[test]
fn power_enable_failure_and_lost_reply() {
    let steps = [
        Step::Bandwidth(8_000_000_000),
        Step::Supplies(true),
        Step::Bridge(0, true),
        Step::Bridge(1, false),
        Step::Clocks(1_000_000_000),
        Step::Processor(Firmware::Boot),
        Step::Cache(true),
    ];
    for failed in steps {
        let s = world();
        let mut buf = [0; SCRATCH_WORDS];
        let mut c = open(&s, s.mmio(), &mut buf).unwrap();
        let mut p = Power {
            failure: Some((failed, Kind::Timeout)),
            ..Power::default()
        };
        assert_eq!(
            s.run(c.start(&s, &mut p)),
            Err(Fault::Power(Kind::Timeout).into())
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(p.calls.last(), Some(&Step::Bandwidth(0)));
        if matches!(failed, Step::Bridge(..)) {
            let step = match failed {
                Step::Bridge(n, _) => Step::Bridge(n, false),
                _ => unreachable!(),
            };
            assert!(
                p.calls
                    .ends_with(&[step, Step::Supplies(false), Step::Bandwidth(0)])
            );
        }
        ended(&s, &mut c, &mut p);
        s.run(c.start(&s, &mut p)).unwrap();
        ended(&s, &mut c, &mut p);
    }
}
#[test]
fn shutdown_failure_keeps_leases_pinned_until_retry() {
    let s = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut c, mut p) = active(&s, &mut buf);
    let id = start(&s, &mut c, decoder(Pixel::Nv12Ubwc));
    let request = stage(&s, &mut c, id, 0);
    c.enqueue(&s, id, request).unwrap();
    p.failure = Some((Step::Processor(Firmware::Shutdown), Kind::Timeout));
    assert_eq!(
        s.run(c.stop(&s, &mut p)),
        Err(Fault::Power(Kind::Timeout).into())
    );
    assert_eq!(c.instance(id).unwrap().queue(Port::Input).pending(), 1);
    assert!(matches!(
        c.unregister(id),
        Err(Error::Invalid(Invalid::Busy))
    ));
    assert_eq!(p.calls.last(), Some(&Step::Processor(Firmware::Shutdown)));
    ended(&s, &mut c, &mut p);
    assert_eq!(c.instance(id).unwrap().queue(Port::Input).occupied(), 0);
    assert_eq!(c.instance(id).unwrap().queue(Port::Output).occupied(), 0);
    c.unregister(id).unwrap();
}
#[test]
fn cancel_during_reset_boot_session_ack_and_collapse() {
    let s = world();
    let mut buf = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut buf).unwrap();
    let mut p = Power::default();
    assert!(s.run_within(us(50), c.start(&s, &mut p)).is_none());
    assert_eq!(c.state(), State::Starting);
    ended(&s, &mut c, &mut p);
    assert!(p.calls.ends_with(&[
        Step::Bridge(0, false),
        Step::Supplies(false),
        Step::Bandwidth(0)
    ]));
    p.stall = Some(Step::Processor(Firmware::Boot));
    assert!(s.run_within(us(1000), c.start(&s, &mut p)).is_none());
    ended(&s, &mut c, &mut p);
    assert!(p.calls.contains(&Step::Processor(Firmware::Shutdown)));
    p.stall = None;
    s.run(c.start(&s, &mut p)).unwrap();
    let id = c.register(instance(&s, encoder())).unwrap();
    assert!(
        s.run_within(us(5), c.execute(&s, id, Op::Open, |_| {}))
            .is_none()
    );
    let token = c.instance(id).unwrap().pending().unwrap().1;
    assert_eq!(c.issue(&s, id, Op::Open), Err(Invalid::Busy.into()));
    assert_eq!(s.run(c.suspend(&s, &mut p)), Err(Invalid::Busy.into()));
    s.run(c.wait_for(&s, token, |_| {})).unwrap();
    assert_eq!(
        s.run(c.wait_for(&s, token, |_| {})),
        Err(Invalid::Token.into())
    );
    assert!(s.run_within(us(5), c.suspend(&s, &mut p)).is_none());
    assert_eq!(c.state(), State::Suspending);
    ended(&s, &mut c, &mut p);
}
#[test]
fn cancelled_zero_bandwidth_transition_is_released() {
    let s = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut c, mut p) = active(&s, &mut buf);
    assert_eq!(s.run(c.scale(&s, &mut p)).unwrap().bandwidth, 0);
    let id = c.register(instance(&s, encoder())).unwrap();
    let next = cfg()
        .policy
        .select(c.instance(id).unwrap().demand().unwrap())
        .unwrap();
    p.stall = Some(Step::Bandwidth(next.bandwidth));
    assert!(s.run_within(us(100), c.scale(&s, &mut p)).is_none());
    assert_eq!(c.state(), State::Scaling);
    ended(&s, &mut c, &mut p);
    assert_eq!(p.calls.last(), Some(&Step::Bandwidth(0)));
}
#[test]
fn missing_responses_and_remove() {
    let s = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut c, mut p) = active(&s, &mut buf);
    assert!(matches!(
        s.run(c.wait_next(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Message,
            ..
        })
    ));
    assert_eq!(c.state(), State::Running);
    s.with_device(|m, _| {
        m.inject(Faults {
            collapse: true,
            ..Faults::default()
        });
    });
    assert!(matches!(
        s.run(c.suspend(&s, &mut p)),
        Err(Error::Timeout {
            waiting_for: Wait::Collapse,
            ..
        })
    ));
    ended(&s, &mut c, &mut p);
    s.with_device(|m, _| {
        m.inject(Faults {
            drop: Some(MessageId::Open),
            ..Faults::default()
        });
    });
    s.run(c.start(&s, &mut p)).unwrap();
    let id = c.register(instance(&s, encoder())).unwrap();
    assert!(matches!(
        s.run(c.execute(&s, id, Op::Open, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    ended(&s, &mut c, &mut p);
    s.run(c.start(&s, &mut p)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s, &mut p)), Err(Error::Gone));
    assert_eq!(s.run(c.start(&s, &mut p)), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(p.calls.last(), Some(&Step::Bandwidth(0)));
}
#[test]
fn watchdog_interrupt_and_stale_snapshot() {
    let s = world();
    let mut buf = [0; SCRATCH_WORDS];
    let (mut c, mut p) = active(&s, &mut buf);
    c.ping(&s, 18).unwrap();
    s.advance(us(50));
    let irq = c.irq_handle().take_irq().unwrap().unwrap();
    s.with_device(|m, cx| m.watchdog(cx, b"ring stalled"));
    c.on_irq(&s, irq).unwrap();
    assert!(s.irq_asserted());
    assert_eq!(c.poll(&s), Err(Fault::Watchdog.into()));
    let mut bytes = [0; 32];
    assert_eq!(c.failure_reason(&s, &mut bytes), Ok(12));
    assert_eq!(&bytes[..12], b"ring stalled");
    ended(&s, &mut c, &mut p);
    s.run(c.start(&s, &mut p)).unwrap();
    s.with_device(|m, cx| m.watchdog(cx, b"watchdog"));
    assert_eq!(s.run(c.suspend(&s, &mut p)), Err(Fault::Watchdog.into()));
    ended(&s, &mut c, &mut p);
}

#[test]
fn external_shutdown_revokes_dma_before_mappings_are_reused() {
    let sim = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut driver = open(&sim, sim.mmio(), &mut scratch).unwrap();
    let mut ledger = Power::default();
    let mut port = qcom_vidc_model::Port {
        sim: &sim,
        power: &mut ledger,
    };
    sim.run(driver.start(&sim, &mut port)).unwrap();
    let id = start(&sim, &mut driver, encoder());
    let request = stage(&sim, &mut driver, id, 0);
    driver.enqueue(&sim, id, request).unwrap();
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Output).pending(),
        1
    );
    sim.run(driver.stop(&sim, &mut port)).unwrap();
    driver.unregister(id).unwrap();
    sim.with_device(|m, _| m.unmap_all());
    sim.advance(us(500));
    sim.with_device(|m, _| {
        assert_eq!(m.registrations(id.raw()), 0);
        assert_eq!(m.samples(), []);
        assert_eq!(m.violation(), None);
    });
}

#[test]
fn power_up_holds_each_bridge_for_the_configured_interval() {
    let measure = |period| {
        let s = world();
        let mut scratch = [0; SCRATCH_WORDS];
        let mut config = cfg();
        config.timeouts.bridge = period;
        let mut c = qcom_vidc::Controller::new(
            s.mmio(),
            Buffers {
                shared: alloc(&s, transport::SHARED),
                scratch: &mut scratch,
            },
            config,
        )
        .unwrap();
        let mut p = Power::default();
        s.run(c.start(&s, &mut p)).unwrap();
        let now = s.now();
        ended(&s, &mut c, &mut p);
        now
    };
    assert_eq!(qcom_vidc::Timeouts::LINUX.bridge, us(400));
    assert_eq!(measure(us(400)), measure(us(100)) + us(600));
}
