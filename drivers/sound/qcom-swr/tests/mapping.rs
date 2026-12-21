//! Clock demand, assignment tables and per-device capture offsets.
mod common;
use common::{node, number, port, route, world};
use proptest::prelude::*;
use qcom_swr::{Clock, DeviceTiming, Error, Invalid, PortTiming, Table, regs};
use soundwire::{Bank, Direction, Mapping, Path, Protocol, Request, Timing, wire::Field};

fn request(n: u8) -> Request {
    Request {
        device: number(n),
        port: port(2),
        target: n + 10,
        rate: 0,
        channels: 4,
        direction: Direction::Capture,
        prepare: false,
    }
}
fn map(n: u8) -> Mapping {
    Mapping {
        target: n + 10,
        port: port(3),
        channels: 1 << (n - 1),
    }
}
fn manager() -> PortTiming {
    PortTiming {
        port: port(3),
        protocol: Protocol::Pdm,
        timing: Timing::new(16, 8),
    }
}
fn device(n: u8, offset: u8) -> DeviceTiming {
    DeviceTiming {
        device: number(n),
        port: port(2),
        timing: Timing::new(16, offset),
    }
}

#[test]
fn zero_vote_active_uses_full_clock_and_wide_frame() {
    for clock in [Clock::Mhz9p6, Clock::Mhz12p288, Clock::Native] {
        let requests = [request(1)];
        let layout = clock.layout(&requests).unwrap();
        assert_eq!(layout.clock_hz(), clock as u32);
        assert_eq!(layout.frame().columns(), 16);
        assert_eq!(clock.layout(&[]).unwrap().frame().columns(), 2);
        assert_eq!(
            clock.schedule(0, &[route(1, 1)]).unwrap().frame(),
            layout.frame()
        );
    }
}

#[test]
fn per_device_offsets_are_folded_before_programming_both_banks() {
    let (s, mut c) = world();
    s.with_device(|m, _| m.attach(node(2)));
    s.run(c.start(&s)).unwrap();
    let clock = Clock::Mhz9p6;
    let table = Table {
        mappings: &[map(1), map(2)],
        ports: &[manager()],
        devices: &[device(1, 7), device(2, 5)],
    };
    let mut paths = [Path::EMPTY; 3];
    let requests = [request(1), request(2)];
    let shared = clock
        .layout(&requests)
        .unwrap()
        .schedule(table, &mut paths)
        .unwrap();
    assert_eq!(shared.paths().len(), 2);
    assert_eq!(shared.peer(number(2), port(2), 2), Some((port(3), 1)));
    s.run(c.configure(&s, shared)).unwrap();
    s.with_device(|m, _| {
        for b in [Bank::Zero, Bank::One] {
            assert_eq!(
                m.value(regs::banked(regs::DP_PORT_CTRL_BANK, port(3), b)),
                0x0300_050f
            );
            for (n, offset) in [(1, 7), (2, 5)] {
                let d = &m.bus.devices[&number(n)];
                assert_eq!(d.reg(port(2).register(b, Field::Offset1)), offset);
                assert_eq!(d.reg(port(2).register(b, Field::Channels)), 4);
            }
        }
        assert_eq!(m.value(regs::frame(Bank::One)), 0x0005_000f);
    });
    let single = clock
        .layout(&requests[..1])
        .unwrap()
        .schedule(table, &mut paths)
        .unwrap();
    s.run(c.configure(&s, single)).unwrap();
    s.with_device(|m, _| {
        for b in [Bank::Zero, Bank::One] {
            assert_eq!(
                m.value(regs::banked(regs::DP_PORT_CTRL_BANK, port(3), b)),
                0x0100_070f
            );
            assert_eq!(
                m.bus.devices[&number(2)].reg(port(2).register(b, Field::Channels)),
                0
            );
        }
    });
    s.run(c.disable(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn playback_keeps_its_manager_timing_and_selects_pcm() {
    let table = Table {
        mappings: &[map(1)],
        ports: &[PortTiming {
            protocol: Protocol::Pcm,
            ..manager()
        }],
        devices: &[device(1, 1)],
    };
    let mut paths = [Path::EMPTY];
    let requests = [Request {
        direction: Direction::Playback,
        ..request(1)
    }];
    let plan = Clock::Mhz9p6
        .layout(&requests)
        .unwrap()
        .schedule(table, &mut paths)
        .unwrap();
    let p = plan.paths()[0];
    assert_eq!(p.manager.timing.offset, 8);
    assert_eq!(p.peripheral.timing.offset, 1);
    assert_eq!(p.protocol, Protocol::Pcm);
    let inherited = Table {
        devices: &[],
        ..table
    };
    let plan = Clock::Mhz9p6
        .layout(&requests)
        .unwrap()
        .schedule(inherited, &mut paths)
        .unwrap();
    assert_eq!(plan.paths()[0].peripheral.timing, manager().timing);
}

#[test]
fn malformed_assignments_rejected_before_io() {
    let requests = [request(1), request(2)];
    let table = Table {
        mappings: &[map(1), map(2)],
        ports: &[manager()],
        devices: &[],
    };
    let layout = Clock::Mhz9p6.layout(&requests).unwrap();
    let mut paths = [Path::EMPTY; 2];
    assert_eq!(
        layout.schedule(table, &mut paths[..1]),
        Err(Error::Invalid(Invalid::Slots))
    );
    for bad in [
        Table {
            mappings: &[],
            ..table
        },
        Table {
            ports: &[],
            ..table
        },
        Table {
            ports: &[manager(), manager()],
            ..table
        },
        Table {
            mappings: &[map(1), map(2), map(1)],
            ..table
        },
        Table {
            mappings: &[
                map(1),
                Mapping {
                    channels: 1,
                    ..map(2)
                },
            ],
            ..table
        },
        Table {
            devices: &[device(1, 1), device(1, 2)],
            ..table
        },
        Table {
            ports: &[PortTiming {
                timing: Timing::new(0, 0),
                ..manager()
            }],
            ..table
        },
    ] {
        assert_eq!(
            layout.schedule(bad, &mut paths),
            Err(Error::Invalid(Invalid::Mapping))
        );
    }
    let bad = Table {
        mappings: &[Mapping {
            port: port(9),
            ..map(1)
        }],
        ..table
    };
    assert_eq!(
        layout.schedule(bad, &mut paths),
        Err(Error::Invalid(Invalid::Port))
    );
}

#[test]
fn clock_and_channel_capacity_limits() {
    let clock = Clock::Mhz9p6;
    let r = |rate| Request { rate, ..request(1) };
    assert_eq!(
        clock.layout(&[r(0); 65]),
        Err(Error::Invalid(Invalid::Slots))
    );
    assert_eq!(
        clock.layout(&[r(1), r(u32::MAX)]),
        Err(Error::Invalid(Invalid::Clock))
    );
    assert_eq!(
        clock.layout(&[r(1), r(9_600_000)]),
        Err(Error::Invalid(Invalid::Clock))
    );
    for (a, b, hz, cols) in [
        (250_000, 350_000, 600_000, 2),
        (300_000, 300_001, 4_800_000, 16),
        (3_000_000, 1_800_001, 9_600_000, 16),
    ] {
        let requests = [r(a), r(b)];
        let layout = clock.layout(&requests).unwrap();
        assert_eq!(layout.clock_hz(), hz);
        assert_eq!(layout.frame().columns(), cols);
    }
}
proptest! {
    #[test]
    fn map_order_independent(a in any::<u8>(),b in any::<u8>()){
        let table=Table{mappings:&[map(1),map(2)],ports:&[manager()],devices:&[device(1,a),device(2,b)]};
        for requests in [[request(1),request(2)],[request(2),request(1)]]{
            let mut paths=[Path::EMPTY;2];
            let plan=Clock::Mhz12p288.layout(&requests).unwrap().schedule(table,&mut paths).unwrap();
            let (m,_,_)=plan.managers().next().unwrap();
            prop_assert_eq!(m.timing.offset,a.min(b));
            prop_assert_eq!(m.channels,3);
        }
    }
}
