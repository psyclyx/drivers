//! Exclusivity, resource handoff, failure, loss handling and reset.
mod common;
use common::*;
use hw::{Mmio, Reg, time::us};
use pablo_votf::{
    Addressing, Config, Endpoint, Error, Fault, Invalid, Module, Node, Rate, Route, Service, Sink,
    State, Unsupported, Wait, regs as r,
};
use pablo_votf_model::Fault as Inject;

#[test]
fn mapping_and_exclusive_handoff() {
    let s = world();
    let mut c = host(&s, cfg());
    assert_eq!(c.config(), &cfg());
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.connect(&s, BASIC), Err(Invalid::State.into()));
    assert_eq!(s.run(c.recover(&s)), Err(Invalid::State.into()));
    assert_eq!(s.records().len(), 0);
    let other = hw::Window::new(s.mmio(), r::APERTURE);
    other.write(r::RING, 1);
    assert_eq!(s.run(c.start(&s)), Err(Fault::InUse(B).into()));
    assert_eq!(s.mmio().read(r::CLOCK), 0);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(other.read(r::RING), 1);
    other.write(r::RING, 0);
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(s.run(c.start(&s)), Err(Invalid::State.into()));
    s.with_device(|m, _| {
        assert_eq!(m.config().modules, [Module::Server2x2, Module::Server16x16]);
        for (index, ip) in [A, B].into_iter().enumerate() {
            assert_eq!(m.word(index, r::LOCAL), u32::from(ip));
            for reg in [r::CLOCK, r::RING, r::MODE, r::SELECT] {
                assert_eq!(m.word(index, reg), 1);
            }
            for id in 0..16 {
                let module = m.config().modules[index];
                for p in [module.writer(id), module.reader(id)].into_iter().flatten() {
                    assert_eq!(m.word(index, p.0), 0);
                }
            }
        }
    });
    s.run(c.stop(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
    assert_eq!(other.read(r::RING), 0);
    assert_eq!(s.mmio().read(r::CLOCK), 0);
}
#[test]
fn topology_and_rate_rejections_have_no_hardware_effects() {
    let s = world();
    let mut c = bring_up(&s);
    let mark = s.records().len();
    let mut service = BASIC;
    service.route.source.id = 2;
    assert_eq!(c.connect(&s, service), Err(Invalid::Channel(2).into()));
    for plan in [
        Service::output(ROUTE, Rate::lines(1, 2)),
        Service::input(ROUTE, Sink::new(Rate::lines(1, 2), 20)),
        Service::lines(Route::new(Endpoint::new(1, 0), Endpoint::new(2, 0)), 32),
        Service {
            writer: None,
            reader: None,
            ..BASIC
        },
    ] {
        assert_eq!(c.connect(&s, plan), Err(Invalid::Route.into()));
    }
    for plan in [
        Service::lines(ROUTE, 0),
        Service::lines(ROUTE, 16384),
        Service {
            writer: Some(Rate::lines(1, 0)),
            ..BASIC
        },
        Service {
            writer: Some(Rate::lines(256, 1)),
            ..BASIC
        },
    ] {
        assert_eq!(c.connect(&s, plan), Err(Invalid::Geometry.into()));
    }
    let wrong = Service {
        writer: Some(Rate::packed(64, 16, 1, 3)),
        ..BASIC
    };
    assert_eq!(c.connect(&s, wrong), Err(Unsupported::Unit.into()));
    assert_eq!(s.records().len(), mark);
    c.connect(&s, BASIC).unwrap();
    assert_eq!(c.connect(&s, BASIC), Err(Invalid::Occupied.into()));
    assert_eq!(
        s.run(c.disconnect(&s, Route::new(Endpoint::new(A, 0), ROUTE.destination))),
        Err(Invalid::Route.into())
    );
    assert!(c.claimed(ROUTE));
    s.run(c.stop(&s)).unwrap();
    assert!(!c.claimed(ROUTE));
}

#[test]
fn invalid_mapping_input() {
    use hw::testing::ZeroMmio;
    use pablo_votf::Controller;
    let node = Node::new(A, Module::Server2x2);
    let empty: [ZeroMmio; 0] = [];
    assert_eq!(
        Controller::new(empty, Config::new([])).err(),
        Some(Invalid::Topology.into())
    );
    let mut params = cfg();
    params.nodes[1] = node;
    assert_eq!(
        Controller::new([ZeroMmio, ZeroMmio], params).err(),
        Some(Invalid::Topology.into())
    );
    let mut params = cfg();
    params.nodes[0].addressing = Addressing::Short;
    assert_eq!(BASIC.validate(&params), Err(Invalid::Address(A).into()));
    params.nodes[0].ip = 3;
    let small = Service::lines(Route::new(Endpoint::new(3, 0), ROUTE.destination), 16);
    assert_eq!(small.validate(&params), Err(Invalid::Address(B).into()));
    params.nodes[0].module = Module::Agent6x4;
    assert_eq!(BASIC.validate(&params), Err(Unsupported::Module.into()));
    params.timeouts.flush.poll = us(0);
    assert_eq!(BASIC.validate(&params), Err(Invalid::Bound.into()));
}

#[test]
fn cancelled_reset_drain_and_stop() {
    let s = world();
    let mut c = host(&s, cfg());
    assert_eq!(s.run_within(us(1), c.start(&s)), None);
    assert_eq!(c.state(), State::Starting);
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    c.connect(&s, BASIC).unwrap();
    assert_eq!(s.run_within(us(1), c.disconnect(&s, ROUTE)), None);
    assert_eq!(c.state(), State::Draining);
    assert!(c.claimed(ROUTE));
    assert_eq!(c.connect(&s, BASIC), Err(Invalid::State.into()));
    s.run(c.recover(&s)).unwrap();
    assert!(!c.claimed(ROUTE));
    c.connect(&s, BASIC).unwrap();
    assert_eq!(s.run_within(us(1), c.reset_core(&s)), None);
    assert_eq!(c.state(), State::Resetting);
    assert_eq!(s.run_within(us(1), c.stop(&s)), None);
    assert_eq!(c.state(), State::Stopping);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn bounded_reset_and_flush() {
    let s = world();
    for (fault, wait) in [
        (Inject::Wrapper(0), Wait::Wrapper),
        (Inject::Reset(1), Wait::Reset),
        (Inject::Flush(0), Wait::Writer),
        (Inject::Flush(1), Wait::Reader),
    ] {
        let mut c = host(&s, cfg());
        s.with_device(|m, _| m.inject(fault));
        let r = match wait {
            Wait::Wrapper => s.run(c.start(&s)),
            Wait::Reset => {
                s.run(c.start(&s)).unwrap();
                s.run(c.stop(&s))
            }
            _ => {
                s.run(c.start(&s)).unwrap();
                c.connect(&s, BASIC).unwrap();
                s.run(c.disconnect(&s, ROUTE))
            }
        };
        assert!(
            matches!(r,Err(Error::Timeout{waiting_for,..})if waiting_for==wait),
            "{r:?}"
        );
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| m.inject(Inject::Clear));
        s.run(c.recover(&s)).unwrap();
        c.connect(&s, BASIC).unwrap();
        s.run(c.stop(&s)).unwrap();
    }
}

#[test]
fn partial_program_readback_and_ring_loss() {
    let s = world();
    let mut c = bring_up(&s);
    s.with_device(|m, _| m.inject(Inject::Ignore(0, Reg::new(0x124))));
    assert_eq!(c.connect(&s, BASIC), Err(Fault::Readback(0x124).into()));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| {
        assert_eq!(m.word(1, Reg::new(0x500)), 1);
        m.inject(Inject::Clear);
    });
    s.run(c.recover(&s)).unwrap();
    c.connect(&s, BASIC).unwrap();
    s.with_device(|m, _| m.inject(Inject::Offline(1)));
    assert_eq!(c.status(&s, ROUTE), Err(Fault::Ring(B).into()));
    assert!(c.claimed(ROUTE));
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    c.connect(&s, BASIC).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.status(&s, ROUTE), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(s.run(c.recover(&s)), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
}
#[test]
fn reservation_blocks_only_the_requested_mcsc_triplet() {
    let s = world();
    let mut c = bring_up(&s);
    assert_eq!(
        c.reserve_hwfc(&s, A, 0, true),
        Err(Unsupported::Module.into())
    );
    assert_eq!(
        c.reserve_hwfc(&s, B, 5, true),
        Err(Invalid::Channel(5).into())
    );
    let route = Route::new(Endpoint::new(B, 13), Endpoint::new(A, 0));
    let service = Service::lines(route, 24);
    let other = Service::lines(Route::new(Endpoint::new(B, 15), Endpoint::new(A, 1)), 24);
    c.reserve_hwfc(&s, B, 4, true).unwrap();
    assert_eq!(c.connect(&s, service), Err(Invalid::Occupied.into()));
    c.connect(&s, other).unwrap();
    c.reserve_hwfc(&s, B, 4, false).unwrap();
    c.connect(&s, service).unwrap();
    assert_eq!(
        c.reserve_hwfc(&s, B, 4, true),
        Err(Invalid::Occupied.into())
    );
    s.run(c.reset_core(&s)).unwrap();
    c.reserve_hwfc(&s, B, 4, true).unwrap();
    assert!(!c.claimed(route));
    assert!(!c.claimed(other.route));
    s.run(c.stop(&s)).unwrap();
}
