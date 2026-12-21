//! CPU aggregation, idle timing, timers and firmware integration.
use hw::{Instant, Mmio, testing::ZeroMmio, time::us};
use qcom_lpm::{
    Controller, Error, Instruction, Invalid, Limits, Mode, Request, State, Unsupported,
    regs::{TIMER_CTRL, TIMER_THRESHOLD, TIMER_VAL},
};
use qcom_lpm_model::{Injection, Model, ModelConfig, fixture::config};
use qcom_mpm_model::IPC_BASE;
use rpm::{Resource, Rpm, Set, Vote, sleep::Votes};
use sim::{DMA_BASE, Sim, trace};
fn limits(t: u64) -> Limits {
    Limits {
        wake: Some(Instant::from_nanos(t * 1000)),
        ..Limits::ANY
    }
}
#[test]
fn topology() {
    for cfg in [
        config([1, 1], 1),
        config([1, 4], 1),
        config([0, 3], 1),
        config([1, 2], 4),
    ] {
        assert!(matches!(
            Controller::<ZeroMmio, 2, 2>::new([None, None], cfg),
            Err(Error::Invalid(Invalid::Topology))
        ));
    }
    let mut cfg = config([3], 1);
    cfg.encoding.shift = 2;
    assert!(matches!(
        Controller::<ZeroMmio, 2, 1>::new([None], cfg),
        Err(Error::Invalid(Invalid::Levels))
    ));
    cfg = config([3], 1);
    cfg.groups[0].levels = &[];
    assert!(Controller::<ZeroMmio, 2, 1>::new([None], cfg).is_err());
}
#[test]
fn handoff() {
    let first = Sim::new(
        Model::new(ModelConfig {
            threshold: 11,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let busy = Sim::new(
        Model::new(ModelConfig {
            control: 1,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut controller =
        Controller::<_, 2, 2>::new([Some(first.mmio()), Some(busy.mmio())], config([1, 2], 3))
            .unwrap();
    assert_eq!(controller.start(&first), Err(Invalid::Busy.into()));
    assert_eq!(first.mmio().read(TIMER_THRESHOLD), 11);
    assert_eq!(controller.state(), State::Attached);
    busy.with_device(|d, _| d.vanish());
    assert_eq!(controller.start(&first), Err(Error::Gone));
}
#[test]
fn first_wake() {
    let s = Sim::new(
        Model::new(ModelConfig {
            control: 0x20,
            threshold: 5,
            pending: true,
        }),
        DMA_BASE,
    );
    let m = s.mmio();
    let mut controller = Controller::<_, 3, 1>::new([Some(&m)], config([7], 5)).unwrap();
    controller.start(&s).unwrap();
    assert_eq!(m.read(TIMER_THRESHOLD), 4800);
    assert!(
        controller
            .begin(&s, &(), &(), Request::idle(1, Limits::ANY))
            .is_err()
    );
    for (cpu, t) in [(0, 5000), (2, 12_000)] {
        let req = Request::idle(cpu, limits(t));
        assert!(controller.begin(&s, &(), &(), req).unwrap().broadcast);
        assert!(controller.commit(&s, 1, &(), &mut (), 0).is_err());
        controller.commit(&s, cpu, &(), &mut (), 0).unwrap();
        assert!(controller.begin(&s, &(), &(), req).is_err());
        assert!(controller.set_online(7).is_err());
        assert!(controller.stop(&s).is_err());
        if cpu == 0 {
            assert_eq!(m.read(TIMER_CTRL), 0x20);
        }
    }
    assert_eq!(m.read(TIMER_CTRL), 0x21);
    assert_eq!(m.read(TIMER_VAL), 96_000);
    assert!(!s.irq_asserted());
    s.advance(us(4999));
    assert!(!s.irq_asserted());
    s.advance(us(1));
    assert!(s.irq_asserted());
    controller.exit(&s, 0, &mut ()).unwrap();
    assert_eq!(m.read(TIMER_CTRL), 0x20);
    controller.exit(&s, 2, &mut ()).unwrap();
    controller.set_online(7).unwrap();
    controller.stop(&s).unwrap();
    assert_eq!(m.read(TIMER_THRESHOLD), 5);
    assert_eq!(s.with_device(|d, _| d.errors), 0);
}
#[test]
fn independent_timers() {
    let a = Sim::new(Model::default(), DMA_BASE);
    let b = Sim::new(Model::default(), DMA_BASE);
    let mut controller =
        Controller::<_, 3, 2>::new([Some(a.mmio()), Some(b.mmio())], config([3, 4], 7)).unwrap();
    controller.start(&a).unwrap();
    for cpu in [2, 1, 0] {
        controller
            .begin(&a, &(), &(), Request::idle(cpu, limits(2300)))
            .unwrap();
        controller.commit(&a, cpu, &(), &mut (), 0).unwrap();
    }
    a.with_device(|d, _| d.inject(Some(Injection::Stall)));
    a.advance(us(2400));
    b.advance(us(2400));
    assert!(!a.irq_asserted() && b.irq_asserted());
    controller.exit(&a, 2, &mut ()).unwrap();
    assert!(a.with_device(|d, _| d.deadline()).is_some());
    a.with_device(|d, _| d.inject(None));
    a.tick();
    assert!(a.irq_asserted());
    controller.exit(&a, 0, &mut ()).unwrap();
    controller.exit(&a, 1, &mut ()).unwrap();
    controller.stop(&a).unwrap();
}
#[test]
fn governor_and_abort() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut controller = Controller::<_, 1, 1>::new([Some(s.mmio())], config([1], 1)).unwrap();
    controller.start(&s).unwrap();
    for (exit, depth) in [(0, 0), (49, 0), (50, 1), (124, 1), (125, 2)] {
        let req = Request::idle(
            0,
            Limits {
                latency_us: exit,
                ..Limits::ANY
            },
        );
        assert_eq!(controller.begin(&s, &(), &(), req).unwrap().level, depth);
        assert_eq!(
            controller.commit(&s, 0, &(), &mut (), 1),
            Err(Invalid::Pending.into())
        );
        controller.exit(&s, 0, &mut ()).unwrap();
    }
    let mut req = Request::idle(0, limits(145));
    assert_eq!(controller.begin(&s, &(), &(), req).unwrap().level, 1);
    s.advance(us(46));
    assert_eq!(
        controller.commit(&s, 0, &(), &mut (), 0),
        Err(Invalid::Pending.into())
    );
    controller.exit(&s, 0, &mut ()).unwrap();
    req.cpu_cap = 0;
    controller.begin(&s, &(), &(), req).unwrap();
    assert_eq!(
        controller.commit(&s, 0, &(), &mut (), 0).unwrap(),
        Instruction::Wfi
    );
    controller.exit(&s, 0, &mut ()).unwrap();
    req = Request::idle(0, limits(2000));
    req.mode = Mode::Suspend;
    assert!(!controller.begin(&s, &(), &(), req).unwrap().broadcast);
    controller.commit(&s, 0, &(), &mut (), 0).unwrap();
    assert!(s.with_device(|d, _| d.deadline()).is_none());
    controller.exit(&s, 0, &mut ()).unwrap();
    assert_eq!(trace::count_writes(&s.records(), TIMER_VAL.offset), 0);
}
#[test]
fn interrupted() {
    let h = Sim::new(qcom_mpm_model::Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut wake =
        qcom_mpm::Controller::new(m.window(0), m.window(IPC_BASE), qcom_mpm::Config::HOLI);
    wake.start(&h).unwrap();
    let mut votes = rpm_model::Model::default();
    let mut controller = Controller::<ZeroMmio, 2, 1>::new([None], config([3], 3)).unwrap();
    controller.start(&h).unwrap();
    for stage in 0..3 {
        controller
            .begin(&h, &votes, &wake, Request::idle(0, Limits::ANY))
            .unwrap();
        controller.commit(&h, 0, &votes, &mut wake, 0).unwrap();
        let mut req = Request::idle(1, Limits::ANY);
        req.mode = Mode::Quiescing;
        assert!(!controller.begin(&h, &votes, &wake, req).unwrap().notify);
        controller.exit(&h, 1, &mut wake).unwrap();
        req.mode = Mode::Idle;
        assert!(controller.begin(&h, &votes, &wake, req).unwrap().notify);
        if stage == 1 {
            assert!(
                h.run_within(
                    us(0),
                    controller.prepare_system(&h, &mut votes, &mut wake, Some(123), 1)
                )
                .is_none()
            );
            assert_eq!(controller.state(), State::Preparing);
        } else if stage == 2 {
            h.run(controller.prepare_system(&h, &mut votes, &mut wake, Some(123), 1))
                .unwrap();
            assert_eq!(
                controller.commit(&h, 1, &votes, &mut wake, 1),
                Err(Invalid::Pending.into())
            );
        }
        assert_eq!(
            controller.exit(&h, 0, &mut wake).unwrap().is_some(),
            stage != 0
        );
        assert_eq!(controller.state(), State::Interrupted);
        assert_eq!(
            controller.commit(&h, 1, &votes, &mut wake, 0),
            Err(Invalid::State.into())
        );
        assert_eq!(controller.exit(&h, 1, &mut wake).unwrap(), None);
        assert_eq!(wake.state(), qcom_mpm::State::Ready);
    }
    assert_eq!(trace::count_writes(&h.records(), IPC_BASE), 0);
}
#[test]
fn disabled_format() {
    let fw = Sim::new(
        psci_model::Model::new(psci_model::ModelConfig {
            format: psci::Format::Original,
            ..psci_model::ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut m = psci_model::Conduit::new(&fw, fw.mmio());
    let mut provider = psci::Controller::new(psci::Config::LINUX);
    provider.start(&fw, &mut m).unwrap();
    let mut ran = false;
    Instruction::Wfi
        .run(&provider, &mut m, None, || ran = true)
        .unwrap();
    assert!(ran);
    let pc = psci::Entry::new(0x1000, 0);
    let power = psci::PowerState::decode(psci::Format::Extended, 0x4000_0003).unwrap();
    assert_eq!(
        Instruction::Suspend(power).run(&provider, &mut m, pc, || {}),
        Err(Unsupported::Format.into())
    );
    assert_eq!(
        Instruction::Wfi.run(&provider, &mut m, pc, || {}),
        Err(Invalid::Entry.into())
    );
}
#[test]
fn firmware() {
    let h = Sim::new(qcom_mpm_model::Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut wake =
        qcom_mpm::Controller::new(m.window(0), m.window(IPC_BASE), qcom_mpm::Config::HOLI);
    wake.start(&h).unwrap();
    let pin = qcom_mpm::Pin::new(17).unwrap();
    h.run(wake.configure(&h, pin, qcom_mpm::Trigger::Rising, true))
        .unwrap();
    let mut fw = qcom_rpm_model::Firmware::default();
    let mut buf = [0; 128];
    let mut slots = [qcom_rpm::SleepSlot::<1>::EMPTY; 2];
    let mut rpm = qcom_rpm::Controller::new(
        qcom_rpm::Config {
            defer_sleep: true,
            ..qcom_rpm_model::CONFIG
        },
        &mut buf,
        &mut slots,
    )
    .unwrap();
    rpm.start(&h).unwrap();
    let mut votes = rpm.bus(&mut fw);
    let rate = [Vote::word(u32::from_le_bytes(*b"KHz\0"), 19_200)];
    let first = Resource::new(*b"busa", 0);
    h.run(votes.vote(&h, Set::Sleep, first, &rate)).unwrap();
    h.run(votes.vote(&h, Set::Sleep, Resource::new(*b"busa", 1), &rate))
        .unwrap();
    let mut controller = Controller::<ZeroMmio, 2, 1>::new([None], config([3], 3)).unwrap();
    controller.start(&h).unwrap();
    for cpu in 0..2 {
        let plan = controller
            .begin(&h, &votes, &wake, Request::idle(cpu, Limits::ANY))
            .unwrap();
        assert_eq!(plan.notify, cpu == 1);
        if cpu == 0 {
            controller.commit(&h, cpu, &votes, &mut wake, 0).unwrap();
        }
    }
    let compare = 0x0000_0001_0002_0003;
    assert_eq!(
        h.run(controller.prepare_system(&h, &mut votes, &mut wake, Some(compare), 1)),
        Err(Invalid::Busy.into())
    );
    assert!(votes.dirty());
    h.run(controller.prepare_system(&h, &mut votes, &mut wake, Some(compare), 1))
        .unwrap();
    assert!(!votes.dirty());
    h.run(votes.vote(&h, Set::Sleep, first, &rate)).unwrap();
    assert_eq!(
        controller.commit(&h, 1, &votes, &mut wake, 0),
        Err(Invalid::Busy.into())
    );
    h.run(controller.prepare_system(&h, &mut votes, &mut wake, Some(compare), 1))
        .unwrap();
    let call = controller.commit(&h, 1, &votes, &mut wake, 0).unwrap();
    assert_eq!(h.with_device(|d, _| d.deadline()), compare);
    let f = Sim::new(psci_model::Model::default(), DMA_BASE);
    let mut monitor = psci_model::Conduit::new(&f, f.mmio());
    let mut provider = psci::Controller::new(psci::Config::LINUX);
    provider.start(&f, &mut monitor).unwrap();
    let pc = psci::Entry::new(0x1000, 0);
    assert_eq!(
        call.run(&provider, &mut monitor, None, || {}),
        Err(Invalid::Entry.into())
    );
    call.run(&provider, &mut monitor, pc, || panic!()).unwrap();
    assert_eq!(
        provider
            .count(&mut monitor, psci_model::BOOT, 0x4100_0044)
            .unwrap(),
        1
    );
    h.with_device(|d, _| d.input(pin, true));
    let event = controller.exit(&h, 0, &mut wake).unwrap().unwrap();
    assert_eq!(event.replay().collect::<Vec<_>>(), [pin]);
    assert_eq!(controller.exit(&h, 1, &mut wake).unwrap(), None);
    assert_eq!(controller.state(), State::Running);
    assert_eq!(h.with_device(|d, _| d.requests), 1);
}
#[test]
fn futures() {
    let h = hw::NopHal;
    let mut controller = Controller::<ZeroMmio, 1, 1>::new([None], config([1], 1)).unwrap();
    let mut wake = qcom_mpm::Controller::new(ZeroMmio, ZeroMmio, qcom_mpm::Config::HOLI);
    let mut votes = rpm_model::Model::default();
    {
        let f = controller.prepare_system(&h, &mut votes, &mut wake, None, 1);
        hw::testing::assert_send(&f);
        println!("prepare_system {}", size_of_val(&f));
    }
}
