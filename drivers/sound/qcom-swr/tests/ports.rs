//! Data port preparation, clock banking and ownership transitions.
mod common;
use common::{bring_up, config, model, node, number, port, route, world_with};
use hw::time::{ms, us};
use qcom_swr::{Clock, Config, Controller, Cpu, Error, Fault, Invalid, State, Wait, regs};
use qcom_swr_model::{Fault as Inject, ModelConfig};
use sim::{DMA_BASE, Sim, trace};
use soundwire::{Bank, Direction, Manager, Protocol, Timing, wire::Field};
#[test]
fn mirrored_control_and_channel_retirement() {
    let (s, mut c) = bring_up();
    let two = [route(1, 1), route(1, 2)];
    let schedule = Clock::Mhz9p6.schedule(9_600_000, &two).unwrap();
    s.run(Manager::configure(&mut c, &s, schedule)).unwrap();
    assert_eq!(c.bank(), Bank::One);
    assert_eq!(c.active(), 8);
    assert_eq!(s.run(c.stop(&s)), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(s.run(c.suspend(&s)), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(s.run(c.reenumerate(&s)), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(
        s.run(c.prepare_clock(&s, Clock::Native)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.with_device(|m, _| {
        let d = &m.bus.devices[&number(1)];
        let dp = port(2);
        assert_eq!(d.bank, Bank::One);
        assert_eq!(d.channels(dp), 3);
        assert_eq!(d.reg(dp.word()), 23);
        assert_eq!(d.reg(dp.prepare()), 3);
        assert_eq!(m.value(regs::frame(Bank::One)), 0x0005_000f);
        assert_eq!(m.value(regs::COMP_FEATURE_CFG), 0x1e);
        assert_eq!(m.value(regs::port(regs::DP_PCM_PORT_CTRL, port(4))), 1);
        for b in [Bank::Zero, Bank::One] {
            let manager = port(4);
            assert_eq!(d.reg(dp.register(b, Field::Horizontal)), 0x3c);
            assert_eq!(d.reg(dp.register(b, Field::IntervalHigh)), 1);
            assert_eq!(d.reg(dp.register(b, Field::Channels)), 3);
            assert_eq!(
                m.value(regs::banked(regs::DP_PORT_CTRL_BANK, manager, b)),
                0x0302_078f
            );
            assert_eq!(
                m.value(regs::banked(regs::DP_PORT_HCTRL_BANK, manager, b)),
                0xc3
            );
            assert_eq!(
                m.value(regs::banked(regs::DP_SAMPLECTRL2_BANK, manager, b)),
                1
            );
        }
    });
    let one = Clock::Mhz9p6.schedule(9_600_000, &two[1..]).unwrap();
    s.run(c.configure(&s, one)).unwrap();
    assert_eq!(c.bank(), Bank::Zero);
    s.with_device(|m, _| {
        let d = &m.bus.devices[&number(1)];
        assert_eq!(d.channels(port(2)), 2);
        assert_eq!(d.reg(port(2).prepare()), 2);
    });
    let tr = s.trace();
    assert_eq!(
        trace::writes(&tr, regs::port(regs::DP_BLOCK_CTRL_1, port(4)).offset).len(),
        1
    );
    s.run(c.disable(&s)).unwrap();
    assert_eq!(c.active(), 0);
    assert_eq!(c.bank(), Bank::One);
    s.with_device(|m, _| {
        let d = &m.bus.devices[&number(1)];
        assert_eq!(m.value(regs::COMP_FEATURE_CFG), 6);
        assert_eq!(m.value(regs::port(regs::DP_PCM_PORT_CTRL, port(4))), 0);
        assert_eq!(d.reg(port(2).prepare()), 0);
        for b in [Bank::Zero, Bank::One] {
            assert_eq!(d.reg(port(2).register(b, Field::Channels)), 0);
            assert_eq!(
                m.value(regs::banked(regs::DP_PORT_CTRL_BANK, port(4), b)),
                0
            );
        }
    });
}
#[test]
fn multiple_peripherals_one_manager_port() {
    let cpu = Cpu::Secondary;
    let clock = Clock::Mhz12p288;
    let (s, mut c) = world_with(
        &Config {
            cpu,
            clock,
            ..config()
        },
        ModelConfig {
            cpu,
            ..ModelConfig::default()
        },
    );
    s.with_device(|m, _| m.attach(node(2)));
    s.run(c.start(&s)).unwrap();
    let mut paths = [route(1, 1), route(2, 2)];
    for (i, p) in paths.iter_mut().enumerate() {
        p.direction = Direction::Capture;
        p.protocol = Protocol::Pdm;
        p.prepare = false;
        p.manager.timing = Timing::new(4, 0);
        p.peripheral.timing = Timing::new(4, i as u8);
        p.peripheral.channels = 1;
    }
    let plan = clock.schedule(5_000_000, &paths).unwrap();
    s.run(c.configure(&s, plan)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.value(regs::frame(Bank::One)), 0x0002_011f);
        for i in 1..=2 {
            let node = &m.bus.devices[&number(i)];
            assert_eq!(node.channels(port(2)), 1);
            assert_eq!(node.reg(0x224), i - 1);
            assert_eq!(node.reg(0x234), i - 1);
        }
    });
    s.run(c.configure(&s, clock.schedule(500_000, &paths[..1]).unwrap()))
        .unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.value(regs::frame(Bank::Zero)), 0x0002_0418);
        assert_eq!(m.bus.devices[&number(2)].channels(port(2)), 0);
        assert_eq!(
            m.value(regs::banked(regs::DP_PORT_CTRL_BANK, port(4), Bank::Zero)),
            0x0100_0003
        );
    });
}
#[test]
fn invalid_changes_rejected_without_io() {
    let s = Sim::new(model(ModelConfig::default()), DMA_BASE);
    let mut c = Controller::<_, 1>::new(s.mmio(), None, config()).unwrap();
    let clock = Clock::Mhz9p6;
    s.run(c.start(&s)).unwrap();
    s.run(c.configure(&s, clock.schedule(9_600_000, &[route(1, 1)]).unwrap()))
        .unwrap();
    let before = s.records().len();
    let mut other = route(1, 1);
    other.manager.timing.word = Some(16);
    assert_eq!(
        s.run(c.configure(&s, clock.schedule(9_600_000, &[other]).unwrap())),
        Err(Error::Invalid(Invalid::Channel))
    );
    let pair = [route(1, 1), route(2, 2)];
    assert_eq!(
        s.run(c.configure(&s, clock.schedule(9_600_000, &pair).unwrap())),
        Err(Error::Invalid(Invalid::Slots))
    );
    other.manager.port = port(14);
    assert_eq!(
        s.run(c.configure(&s, clock.schedule(9_600_000, &[other]).unwrap())),
        Err(Error::Invalid(Invalid::Port))
    );
    assert_eq!(s.records().len(), before);
    assert_eq!(c.active(), 8);
    s.with_device(|m, _| {
        m.detach(number(1));
    });
    assert_eq!(s.run(c.disable(&s)), Err(Error::Device(Fault::Detached(1))));
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.active(), 0);
}
#[test]
fn stuck_prepare_switch_and_special() {
    let paths = [route(1, 1)];
    let plan = Clock::Mhz9p6.schedule(9_600_000, &paths).unwrap();
    for (fault, label) in [
        (None, Wait::Port),
        (Some(Inject::Broadcast), Wait::Special),
        (Some(Inject::Bank), Wait::Bank),
    ] {
        let (s, mut c) = bring_up();
        s.with_device(|m, _| {
            m.bus.devices.get_mut(&number(1)).unwrap().stalled = fault.is_none();
            m.inject(fault);
        });
        let result = s.run_within(ms(20), c.configure(&s, plan)).unwrap();
        assert!(
            matches!(result,Err(Error::Timeout{waiting_for,..})if waiting_for==label),
            "{result:?}"
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(s.run(c.disable(&s)), Err(Error::Invalid(Invalid::State)));
        s.with_device(|m, _| {
            m.inject(None);
            m.bus.devices.get_mut(&number(1)).unwrap().stalled = false;
        });
        s.run(c.recover(&s)).unwrap();
        s.run(c.configure(&s, plan)).unwrap();
        s.run(c.disable(&s)).unwrap();
    }
}
#[test]
fn cancelled_switch_is_not_a_completed_schedule() {
    let (s, mut c) = bring_up();
    let paths = [route(1, 3)];
    let plan = Clock::Mhz9p6.schedule(9_600_000, &paths).unwrap();
    assert!(s.run_within(us(40), c.configure(&s, plan)).is_none());
    assert_eq!(c.state(), State::Changing);
    assert_eq!(c.active(), 0);
    s.run(c.recover(&s)).unwrap();
    s.run(c.configure(&s, plan)).unwrap();
    assert_eq!(c.active(), 8);
}

#[test]
fn replaced_target_never_receives_an_old_bank_teardown() {
    let (s, mut c) = bring_up();
    let handle = c.irq_handle().unwrap();
    c.on_irq(handle.take_irq().unwrap().unwrap()).unwrap();
    let assignment = soundwire::Bus::assignment(&c, number(1));
    let one = [route(1, 1)];
    let schedule = Clock::Mhz9p6.schedule(9_600_000, &one).unwrap();
    s.run(c.configure(&s, schedule)).unwrap();
    // Both changes are in a single PING snapshot.
    s.with_device(|m, _| {
        m.detach(number(1));
        m.attach(node(1));
    });
    let changes = c.on_irq(handle.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!((changes.detached, changes.attached), (2, 2));
    assert_ne!(soundwire::Bus::assignment(&c, number(1)), assignment);
    let count = s.with_device(|m, _| m.bus.commands.len());
    assert_eq!(s.run(c.disable(&s)), Err(Error::Device(Fault::Detached(1))));
    assert_eq!(
        s.run(c.configure(&s, schedule)),
        Err(Error::Device(Fault::Detached(1)))
    );
    assert_eq!(s.with_device(|m, _| m.bus.commands.len()), count);
    s.run(c.recover(&s)).unwrap();
    s.run(c.configure(&s, schedule)).unwrap();
    s.run(c.disable(&s)).unwrap();
}
#[test]
fn second_generation_ports() {
    let cfg = Config {
        cpu: Cpu::Environment,
        ports: 14,
        ..config()
    };
    let hardware = ModelConfig {
        revision: qcom_swr::Version::V2p0 as u32,
        cpu: Cpu::Environment,
        params: ModelConfig::default()
            .params
            .with(regs::Params::DOUT_PORTS, 12)
            .with(regs::Params::DIN_PORTS, 0),
        ..ModelConfig::default()
    };
    let (s, mut c) = world_with(&cfg, hardware);
    s.run(c.start(&s)).unwrap();
    let mut path = route(1, 3);
    path.manager.port = port(12);
    let paths = [path];
    let schedule = Clock::Mhz9p6.schedule(9_600_000, &paths).unwrap();
    s.run(c.configure(&s, schedule)).unwrap();
    assert_eq!(c.active(), 1 << 11);
    s.with_device(|m, _| {
        assert_eq!(m.value(regs::port(regs::DP_PCM_PORT_CTRL, port(12))), 3);
        assert_eq!(m.value(regs::COMP_FEATURE_CFG), 0x40e);
        let control = regs::banked(regs::DP_PORT_CTRL_BANK, port(12), Bank::One);
        assert_eq!(m.value(control) >> 24, 3);
    });
    s.run(c.disable(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.value(regs::port(regs::DP_PCM_PORT_CTRL, port(12))), 0);
    });
    path.manager.port = port(13);
    let paths = [path];
    let schedule = Clock::Mhz9p6.schedule(9_600_000, &paths).unwrap();
    assert_eq!(
        s.run(c.configure(&s, schedule)),
        Err(Error::Invalid(Invalid::Port))
    );
}
