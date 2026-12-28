//! Discovery, control transfers, link errors and power transitions.
mod common;
use common::{bring_up, config, id, node, number, port, route, world, world_with};
use hw::{
    NopHal,
    testing::ZeroMmio,
    time::{ms, us},
};
use qcom_swr::{
    Clock, Config, Controller, Cpu, Error, Fault, Invalid, State, Unsupported, Version, Wait,
    regs::{self, Command, Params},
};
use qcom_swr_model::{Fault as Inject, ModelConfig};
use sim::trace;
use soundwire::{Address, Bank, Bus, Client, Status, wire};

#[test]
fn handoff_control_and_mode_zero() {
    let (s, mut c) = world();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(s.records().len(), 0);
    assert_eq!(c.ping(), Err(Error::Invalid(Invalid::State)));
    s.run(c.handoff(&s)).unwrap();
    assert_eq!(c.detected().unwrap().write_depth, 8);
    assert_eq!(c.state(), State::Ready);
    s.with_device(|m, _| assert_eq!(m.gate(), 0xad));
    s.run(c.start(&s)).unwrap();
    let d = s.run(c.discover(&s, id())).unwrap();
    assert_eq!(d.status, Status::Attached);
    assert_eq!(d.number, number(1));
    let client = Client(d.number);
    assert_eq!(s.run(client.identify(&mut c, &s)), Ok(id()));
    s.run(client.write(&mut c, &s, 0x3320, 0x76)).unwrap();
    assert_eq!(s.run(client.update(&mut c, &s, 0x3320, 0xf, 8)), Ok(0x78));
    let extended = Address::new(0x0132_4021, true).unwrap();
    s.run(client.transfer(&mut c, &s, extended, Some(33)))
        .unwrap();
    s.run(c.suspend(&s)).unwrap();
    assert_eq!(c.state(), State::Sleeping);
    assert!(c.ping().is_err());
    s.with_device(|m, _| assert!(!m.link()));
    s.run(c.resume(&s)).unwrap();
    assert_eq!(s.run(client.transfer(&mut c, &s, extended, None)), Ok(33));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.resets, 2));
    assert_eq!(s.run(client.read(&mut c, &s, 0x3320)), Ok(0));
}
#[test]
fn revisions_and_cpu_windows() {
    for revision in [Version::V1p3, Version::V1p5, Version::V1p5p1, Version::V1p6] {
        for cpu in [Cpu::Primary, Cpu::Secondary] {
            let (s, mut c) = world_with(
                &Config { cpu, ..config() },
                ModelConfig {
                    revision: revision as u32,
                    cpu,
                    ..ModelConfig::default()
                },
            );
            let result = s.run(c.start(&s));
            if cpu == Cpu::Secondary && revision != Version::V1p6 {
                assert_eq!(result, Err(Error::Unsupported(Unsupported::Cpu)));
                continue;
            }
            result.unwrap();
            s.run(c.write(&s, number(1), 0x3030, 0x64)).unwrap();
            assert_eq!(s.run(c.read(&s, number(1), 0x3030)), Ok(0x64));
            let trace = s.trace();
            let wr = if cpu == Cpu::Secondary {
                regs::CPU1_CMD_FIFO_WR_CMD
            } else {
                regs::CMD_FIFO_WR_CMD
            };
            let expected = 0x6411_3030;
            assert_eq!(trace::writes(&trace, wr.offset).last().unwrap().1, expected);
            s.run(c.suspend(&s)).unwrap();
            s.run(c.resume(&s)).unwrap();
            s.run(c.stop(&s)).unwrap();
        }
    }
}
#[test]
fn tag_wrap_and_stale_read() {
    let (s, mut c) = bring_up();
    for i in 0..18 {
        s.run(c.write(&s, number(1), 0x4020, i)).unwrap();
    }
    s.with_device(|m, _| {
        assert_eq!(m.commands[13].get(Command::ID), 14);
        assert_eq!(m.commands[14].get(Command::ID), 0);
        m.inject(Some(Inject::Stale));
    });
    assert_eq!(s.run(c.read(&s, number(1), 0x4020)), Ok(17));
    s.with_device(|m, _| m.inject(Some(Inject::WrongTag)));
    assert!(matches!(
        s.run(c.read(&s, number(1), 0x4020)),
        Err(Error::Device(Fault::Tag(_)))
    ));
    s.with_device(|m, _| {
        assert!(m.flushes >= 1);
        m.inject(None);
    });
    assert_eq!(s.run(c.read(&s, number(1), 0x4020)), Ok(17));
}
#[test]
fn discovery_and_hotplug() {
    let (s, mut c) = bring_up();
    let irq = c.irq_handle().unwrap();
    assert!(s.irq_asserted());
    let changes = c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!(changes.attached, 2);
    assert!(!s.irq_asserted());
    s.with_device(|m, _| {
        m.attach(node(3));
        m.attach(node(6));
        m.detach(number(1));
    });
    let changes = c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!(changes.attached, 0x48);
    assert_eq!(changes.detached, 2);
    assert_eq!(c.find(id()).unwrap(), None);
    assert_eq!(
        s.run(c.write(&s, number(1), 0x2060, 22)),
        Err(Error::Device(Fault::Detached(1)))
    );
    assert!(matches!(
        s.run(c.discover(&s, id())),
        Err(Error::Timeout {
            waiting_for: Wait::Enumerate,
            ..
        })
    ));
    s.with_device(|m, _| {
        let mut d = node(1);
        d.id = node(3).id;
        m.attach(d);
    });
    assert_eq!(c.find(node(3).id), Err(Error::Device(Fault::Duplicate)));
    assert_eq!(
        c.device(number(7)),
        Err(Error::Invalid(Invalid::Peripheral))
    );
}
#[test]
fn two_alerts_and_cascade() {
    let (s, mut c) = bring_up();
    s.with_device(|m, _| m.attach(node(4)));
    let irq = c.irq_handle().unwrap();
    for n in [number(1), number(4)] {
        c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
        s.run(c.enable_alerts(&s, n, wire::IMPLEMENTATION)).unwrap();
        s.with_device(|m, _| {
            m.bus
                .devices
                .get_mut(&n)
                .unwrap()
                .signal(wire::IMPLEMENTATION);
        });
    }
    s.run(c.write(&s, number(4), port(13).mask(), 3)).unwrap();
    s.with_device(|m, _| {
        m.bus
            .devices
            .get_mut(&number(4))
            .unwrap()
            .signal_port(port(13), 1);
    });
    let pending = c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!(pending.alerts, 0x12);
    for n in [number(1), number(4)] {
        let alert = s.run(Client(n).alert(&mut c, &s)).unwrap();
        assert_eq!(alert.causes, wire::IMPLEMENTATION);
        if n == number(4) {
            assert!(alert.pending(port(13)));
            s.run(c.write(&s, n, port(13).interrupt(), 1)).unwrap();
        }
        s.run(c.acknowledge(&s, n, alert)).unwrap();
    }
    assert_eq!(irq.take_irq(), Ok(None));
    s.with_device(|m, _| m.raise(regs::CLASH | regs::COLLISION | regs::SPECIAL));
    let fault = c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!(fault.check(), Err(Error::Device(Fault::Collision(0x108))));
    assert_eq!(irq.take_irq(), Ok(None));
}
#[test]
fn startup_faults() {
    let (s, mut c) = world();
    s.with_device(|m, _| m.inject(Some(Inject::Gate)));
    assert_eq!(s.run(c.start(&s)), Err(Error::Device(Fault::Clock)));
    s.with_device(|m, _| m.inject(Some(Inject::Clock)));
    assert!(matches!(
        s.run(c.recover(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Clock,
            ..
        })
    ));
    s.with_device(|m, _| m.inject(Some(Inject::Enumerate)));
    s.run(c.recover(&s)).unwrap();
    assert_eq!(
        c.find(id()),
        Err(Error::Device(Fault::Enumeration(regs::ENUM_FAILED)))
    );
    s.with_device(|m, _| m.inject(None));
    s.run(c.reenumerate(&s)).unwrap();
    s.run(c.discover(&s, id())).unwrap();
    s.with_device(|m, _| m.inject(Some(Inject::Enumerator)));
    assert!(matches!(
        s.run(c.reenumerate(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Idle,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn fifo_faults() {
    let (s, mut c) = bring_up();
    for (fault, expected) in [
        (Inject::Full, Wait::Transfer),
        (Inject::Stall, Wait::Drain),
        (Inject::Silent, Wait::Response),
    ] {
        s.with_device(|m, _| m.inject(Some(fault)));
        let r = if fault == Inject::Silent {
            s.run(c.read(&s, number(1), 15)).map(|_| ())
        } else {
            s.run(c.write(&s, number(1), 3, 15))
        };
        assert!(
            matches!(r,Err(Error::Timeout{waiting_for,..})if waiting_for==expected),
            "{fault:?}: {r:?}"
        );
    }
    s.with_device(|m, _| m.inject(Some(Inject::Nack)));
    assert_eq!(
        s.run(c.write(&s, number(1), 0x3020, 7)),
        Err(Error::Device(Fault::Fifo(regs::CMD_ERROR)))
    );
    s.with_device(|m, _| m.inject(None));
    s.run(c.write(&s, number(1), 0x3020, 7)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.read(&s, number(1), 0x3020)), Err(Error::Gone));
}
#[test]
fn cancellation_requires_reset() {
    let (s, mut c) = bring_up();
    assert!(
        s.run_within(us(2), c.write(&s, number(1), 0x3008, 5))
            .is_none()
    );
    assert!(c.pending());
    assert_eq!(
        s.run(c.read(&s, number(1), 0x3008)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run_within(ms(50), c.recover(&s)).unwrap().unwrap();
    assert!(!c.pending());
    assert_eq!(s.run(c.read(&s, number(1), 0x3008)), Ok(0));
}
#[test]
fn frequency_switch() {
    for mode_zero in [true, false] {
        let (s, mut c) = world_with(
            &Config {
                mode_zero,
                ..config()
            },
            ModelConfig::default(),
        );
        s.run(c.start(&s)).unwrap();
        s.run(c.prepare_clock(&s, Clock::Native)).unwrap();
        assert_eq!(c.config().clock, Clock::Native);
        if mode_zero {
            assert_eq!(c.state(), State::Sleeping);
            s.run(c.resume(&s)).unwrap();
            assert_eq!(c.bank(), Bank::One);
        } else {
            assert_eq!(c.state(), State::Stopped);
            s.run(c.start(&s)).unwrap();
        }
        assert_eq!(c.ping(), Ok(4));
    }
}
#[test]
fn invalid_geometry_and_capabilities() {
    let cfg = config();
    assert!(Controller::<_, 0>::new(ZeroMmio, None, cfg).is_err());
    assert!(Controller::<_, 1>::new(ZeroMmio, None, Config { ports: 9, ..cfg }).is_err());
    let (s, mut c) = world_with(
        &cfg,
        ModelConfig {
            revision: 0x1234,
            ..ModelConfig::default()
        },
    );
    assert_eq!(
        s.run(c.start(&s)),
        Err(Error::Unsupported(Unsupported::Version(0x1234)))
    );
    let (s, mut c) = world_with(
        &cfg,
        ModelConfig {
            params: Params(0),
            ..ModelConfig::default()
        },
    );
    assert_eq!(s.run(c.start(&s)), Err(Error::Device(Fault::Parameters(0))));
}
#[test]
fn futures() {
    let mut c = Controller::<_, 8>::new(ZeroMmio, None, config()).unwrap();
    let h = NopHal;
    let paths = [route(1, 3)];
    let plan = config().clock.schedule(9_600_000, &paths).unwrap();
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.read(&h, number(1), 1);
        hw::testing::assert_send(&f);
        println!("read {}", size_of_val(&f));
    }
    {
        let f = c.write(&h, number(1), 1, 1);
        hw::testing::assert_send(&f);
        println!("write {}", size_of_val(&f));
    }
    {
        let f = c.configure(&h, plan);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.suspend(&h);
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = c.resume(&h);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = c.wake(&h, &[]);
        hw::testing::assert_send(&f);
        println!("wake {}", size_of_val(&f));
    }
    {
        let f = c.recover(&h);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}

#[test]
fn retaining_wake_preserves_the_alert_and_reclaims_hctl() {
    let (s, mut c) = bring_up();
    let irq = c.irq_handle().unwrap();
    let p = c.find(id()).unwrap().unwrap();
    let first = c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!(first.attached, 2);
    s.run(c.enable_alerts(&s, p.number, 4)).unwrap();
    s.run(c.suspend(&s)).unwrap();
    s.with_device(|m, _| {
        let d = m.bus.devices.get_mut(&p.number).unwrap();
        d.reset();
        d.stopped = true;
        d.signal(wire::IMPLEMENTATION);
        m.request_wake();
        assert_eq!(m.gate(), 0xaf);
    });
    let snapshot = irq.take_irq().unwrap().unwrap();
    assert_eq!(snapshot.ping, 0);
    let first = c.on_irq(snapshot).unwrap();
    assert!(first.wake);
    assert_eq!(first.detached, 0);
    let result = s.run(c.wake(&s, &[(p, 4)])).unwrap();
    assert!(result.wake);
    assert_eq!((result.attached, result.detached, result.alerts), (0, 0, 2));
    assert_eq!(s.with_device(|m, _| m.gate()), 0xad);
    let alert = s.run(Client(p.number).alert(&mut c, &s)).unwrap();
    assert_eq!(alert.causes, 4);
    s.run(c.acknowledge(&s, p.number, alert)).unwrap();
    assert_eq!(
        c.device(p.number).unwrap().unwrap().status,
        Status::Attached
    );
}

#[test]
fn stale_wake_source_is_not_programmed() {
    for removed in [true, false] {
        let (s, mut c) = bring_up();
        let p = c.find(id()).unwrap().unwrap();
        s.run(c.suspend(&s)).unwrap();
        let count = s.with_device(|m, _| {
            let mut d = m.detach(p.number).unwrap();
            if !removed {
                d.id.part ^= 1;
                m.attach(d);
            }
            m.request_wake();
            m.commands.len()
        });
        assert_eq!(
            s.run(c.wake(&s, &[(p, 4)])),
            Err(Error::Device(if removed {
                Fault::Detached(1)
            } else {
                Fault::Identity(1)
            }))
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(s.with_device(|m, _| m.commands.len()), count);
        s.run(c.recover(&s)).unwrap();
    }
}
#[test]
fn source_list_and_hctl_failure() {
    let (s, mut c) = bring_up();
    let p = c.find(id()).unwrap().unwrap();
    s.run(c.suspend(&s)).unwrap();
    let before = s.records().len();
    assert_eq!(
        s.run(c.wake(&s, &[(p, 8)])),
        Err(Error::Invalid(Invalid::Interrupt))
    );
    assert_eq!(
        s.run(c.wake(&s, &[(p, 4), (p, 2)])),
        Err(Error::Invalid(Invalid::Peripheral))
    );
    assert_eq!(s.records().len(), before);
    assert_eq!(c.state(), State::Sleeping);
    s.with_device(|m, _| {
        m.request_wake();
        m.inject(Some(Inject::Gate));
    });
    assert_eq!(
        s.run(c.wake(&s, &[(p, 4)])),
        Err(Error::Device(Fault::Clock))
    );
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(None));
    s.run(c.recover(&s)).unwrap();
}

#[test]
fn subsystem_restart_revokes_queued_alerts_and_live_ports() {
    for interrupted in [false, true] {
        let (s, mut c) = bring_up();
        let bound = c.find(id()).unwrap().unwrap();
        let irq = c.irq_handle().unwrap();
        let earlier = irq.take_irq().unwrap().unwrap();
        assert_eq!(earlier.generation(), c.generation());
        let clock = config().clock;
        s.run(c.configure(&s, clock.schedule(9_600_000, &[route(1, 3)]).unwrap()))
            .unwrap();
        assert_ne!(c.active(), 0);
        if interrupted {
            assert!(
                s.run_within(us(2), c.write(&s, number(1), 0x3008, 5))
                    .is_none()
            );
            assert!(c.pending());
        }
        s.with_device(|m, _| m.power_loss());
        s.clear_trace();
        c.offline(&s);
        assert_eq!(c.state(), State::Offline);
        assert!(!c.pending());
        assert!(c.detected().is_none());
        assert_eq!(c.active(), 0);
        assert_eq!(c.bank(), Bank::Zero);
        assert_eq!(c.on_irq(earlier), Err(Error::Gone));
        assert!(matches!(c.irq_handle(), Err(Error::Gone)));
        assert_eq!(c.ping(), Err(Error::Gone));
        assert_eq!(c.device(bound.number), Err(Error::Gone));
        assert_eq!(c.find(id()), Err(Error::Gone));
        assert_eq!(s.run(c.read(&s, number(1), 0x3008)), Err(Error::Gone));
        assert_eq!(s.trace().len(), 0);
        s.run(c.start(&s)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.gate(), 0xad);
            assert_eq!(m.resets, 2);
        });
        assert_eq!(c.find(id()).unwrap(), Some(bound));
        let fresh = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        assert_eq!((earlier.causes, earlier.ping), (fresh.causes, fresh.ping));
        assert_ne!(earlier.generation(), fresh.generation());
        assert_eq!(c.on_irq(earlier), Err(Error::Gone));
        assert_eq!(c.on_irq(fresh).unwrap().attached, 1 << 1);
        assert_eq!(s.run(c.read(&s, number(1), 0x3008)), Ok(0));
        s.run(c.stop(&s)).unwrap();
    }
}
#[test]
fn retained_link_keeps_its_generation_but_consumers_restart_on_domain_loss() {
    let (s, mut c) = bring_up();
    let previous = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
    s.run(c.suspend(&s)).unwrap();
    s.run(c.resume(&s)).unwrap();
    assert_eq!(c.generation(), previous.generation());
    s.run(c.suspend(&s)).unwrap();
    s.with_device(|m, _| m.power_loss());
    c.offline(&s);
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.on_irq(previous), Err(Error::Gone));
    let retained = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.on_irq(retained), Err(Error::Invalid(Invalid::State)));
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.on_irq(retained), Err(Error::Gone));
}

#[test]
fn reenumeration_retires_snapshots_and_all_unicast_bindings() {
    let (s, mut c) = bring_up();
    let earlier = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
    let stamp = c.generation();
    let old = c.assignment(number(1));
    assert_eq!(old, Some(stamp));
    s.run(c.reenumerate(&s)).unwrap();
    assert_ne!(stamp, c.generation());
    assert_eq!(c.on_irq(earlier), Err(Error::Gone));
    assert_ne!(old, c.assignment(number(1)));
    assert_eq!(c.find(id()).unwrap().unwrap().number, number(1));
}

#[test]
fn hot_unplug_retires_one_binding_without_losing_the_irq_handle() {
    let (s, mut c) = bring_up();
    let irq = c.irq_handle().unwrap();
    c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
    let first = c.assignment(number(1));
    let generation = c.generation();
    s.with_device(|m, _| m.attach(node(3)));
    assert_eq!(
        c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap().attached,
        1 << 3
    );
    let third = c.assignment(number(3));
    s.with_device(|m, _| {
        m.detach(number(1));
    });
    assert_eq!(
        c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap().detached,
        1 << 1
    );
    assert_ne!(c.assignment(number(1)), first);
    assert_eq!(c.assignment(number(3)), third);
    assert_eq!(c.generation(), generation);
    let replacement = c.assignment(number(1));
    let port = &mut c;
    assert_eq!(Bus::assignment(&port, number(1)), replacement);
    s.with_device(|m, _| m.attach(node(1)));
    assert_eq!(
        c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap().attached,
        1 << 1
    );
    assert_eq!(c.assignment(number(1)), replacement);
    assert_eq!(c.assignment(number(3)), third);
    s.run(c.reenumerate(&s)).unwrap();
    assert_ne!(c.assignment(number(1)), replacement);
    assert_ne!(c.assignment(number(3)), third);
}

#[test]
fn missing_ping_retires_a_used_number_before_the_worker_runs() {
    let (s, mut c) = bring_up();
    s.run(c.read(&s, number(1), 0x2060)).unwrap();
    let old = c.assignment(number(1));
    s.with_device(|m, _| {
        m.detach(number(1));
    });
    assert_eq!(
        s.run(c.read(&s, number(1), 0x2060)),
        Err(Error::Device(Fault::Detached(1)))
    );
    let new = c.assignment(number(1));
    assert_ne!(new, old);
    s.with_device(|m, _| m.attach(node(1)));
    s.run(c.read(&s, number(1), 0x2060)).unwrap();
    assert_eq!(new, c.assignment(number(1)));
}
fn second() -> (qcom_swr::Config, ModelConfig) {
    (
        Config {
            ports: 14,
            ..Config {
                cpu: Cpu::Environment,
                ..config()
            }
        },
        ModelConfig {
            revision: Version::V2p0 as u32,
            cpu: Cpu::Environment,
            params: ModelConfig::default()
                .params
                .with(Params::DOUT_PORTS, 13)
                .with(Params::DIN_PORTS, 0),
            ..ModelConfig::default()
        },
    )
}
#[test]
fn second_generation_starts_twice() {
    for revision in [Version::V2p0, Version::V2p1, Version::V2p2] {
        let (cfg, hardware) = second();
        let (s, mut c) = world_with(
            &cfg,
            ModelConfig {
                revision: revision as u32,
                ..hardware
            },
        );
        s.run(c.start(&s)).unwrap();
        assert_eq!(c.detected().unwrap().ports, 13);
        let tr = s.trace();
        let writes =
            |offset| -> Vec<u64> { trace::writes(&tr, offset).iter().map(|w| w.1).collect() };
        assert_eq!(writes(regs::ENUMERATOR_CFG.offset), [0, 1]);
        assert_eq!(writes(regs::COMP_FEATURE_CFG.offset), [0x140e, 0x40e]);
        assert_eq!(writes(regs::EE1_CLK_CTRL.offset), [1, 1]);
        assert_eq!(writes(regs::MCP_BUS_CTRL.offset), [1]);
        assert_eq!(writes(regs::EE1_INTERRUPT_EN.offset), [0, 0x1d_fdfd]);
        // The clock stop of the first pass.
        assert_eq!(writes(regs::EE1_CMD_FIFO_WR_CMD.offset), [0x02ff_0044]);
        s.run(c.discover(&s, id())).unwrap();
        s.run(c.write(&s, number(1), 0x3030, 0x64)).unwrap();
        assert_eq!(s.run(c.read(&s, number(1), 0x3030)), Ok(0x64));
        s.run(c.suspend(&s)).unwrap();
        s.with_device(|m, _| assert!(!m.link()));
        s.run(c.resume(&s)).unwrap();
        assert_eq!(s.run(c.read(&s, number(1), 0x3030)), Ok(0x64));
        s.run(c.stop(&s)).unwrap();
    }
}
#[test]
fn second_generation_interfaces_do_not_mix() {
    let (cfg, hardware) = second();
    for cpu in [Cpu::Primary, Cpu::Secondary] {
        let (s, mut c) = world_with(
            &Config {
                cpu,
                ports: 8,
                ..cfg
            },
            hardware,
        );
        assert_eq!(
            s.run(c.start(&s)),
            Err(Error::Unsupported(Unsupported::Cpu))
        );
    }
    let (s, mut c) = world_with(&cfg, ModelConfig::default());
    assert_eq!(
        s.run(c.start(&s)),
        Err(Error::Unsupported(Unsupported::Cpu))
    );
}
#[test]
fn unanswered_broadcasts_are_no_errors() {
    let (cfg, hardware) = second();
    let (s, mut c) = world_with(&cfg, hardware);
    s.with_device(|m, _| m.detach(number(1)));
    s.run(c.start(&s)).unwrap();
    s.run(c.suspend(&s)).unwrap();
    s.run(c.resume(&s)).unwrap();
    // Serving the asynchronous causes releases the line.
    c.irq_handle().unwrap().take_irq().unwrap().unwrap();
    assert!(!s.irq_asserted());
    // A skipped command to one device is.
    s.with_device(|m, _| {
        m.raise(regs::IGNORED);
        m.attach(common::node(1));
    });
    assert_eq!(
        s.run(c.write(&s, number(1), 0x3030, 1)),
        Err(Error::Device(Fault::Fifo(regs::IGNORED)))
    );
}
#[test]
fn self_generated_synchronization() {
    let (cfg, hardware) = second();
    let (s, mut c) = world_with(
        &Config {
            clock: qcom_swr::Clock::Mhz12p288,
            self_sync: true,
            ..cfg
        },
        hardware,
    );
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.value(regs::SELF_GENERATE_FRAME_SYNC), 1);
        // 64 rows, two columns, 48 frames per period.
        assert_eq!(m.value(regs::frame(Bank::Zero)), 0x002f_0018);
    });
    // Only the bus reset between the two passes.
    let tr = s.trace();
    assert_eq!(trace::writes(&tr, regs::MCP_BUS_CTRL.offset).len(), 1);
}
