//! Whole processor state and DMA paths.
mod common;
use common::{bring_up, close, open, stop, work, world};
use gcip_runtime::Domain;
use google_gxp::{Line, State, regs};
use gs_ssmt::Field;
use gsa::Ownership;
use hw::time::us;

#[test]
fn protected_mcu_and_isolated_client() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    assert_eq!(owner.state(), State::Running);
    assert_eq!(owner.ownership(), Ownership::Running);
    assert_eq!(owner.firmware().unwrap().change, 202);
    assert_eq!(owner.transactions(), Some(0x121));
    assert_eq!(owner.snapshot(&s).unwrap().boot, 7);
    assert_eq!(owner.rate(), Some(178_000));
    assert!(p.power.attached(Domain::Firmware));
    let client = open(&s, &mut owner, &mut p, 2);
    assert!(p.power.attached(Domain::Client(2)));
    s.with_device(|m, _| {
        assert_eq!(m.ports(), [0x3001; 2]);
        assert_eq!(m.register(regs::LPM_OPS.at(116, 4)), 0x1109_0011);
        assert_eq!(m.register(regs::PSM_DMEM_1.at(2, 4096)), 10);
        assert_eq!(m.boots(), &[0]);
        assert_eq!(m.control.allocation(2), Some(client.slice()));
        for bank in &m.routes {
            assert_eq!(bank.word(Field::ReadVid, 2), Some(2));
            assert_eq!(bank.word(Field::WriteVid, 1), Some(0));
        }
    });
    let ticket = owner.submit(&s, client, work()).unwrap();
    s.advance(us(50));
    let irq = owner.irq_handle(Line::User);
    assert!(owner.on_irq(&s, irq.take_irq().unwrap().unwrap()).unwrap());
    let done = owner.poll(&s).unwrap().unwrap();
    assert_eq!(done.ticket, ticket);
    assert_eq!(done.client, client);
    assert!(!done.fenced);
    assert_eq!(owner.outstanding(), 0);
    close(&s, &mut owner, &mut p, client);
    stop(&s, &mut owner, &mut p);
    assert_eq!(owner.state(), State::Stopped);
    assert_eq!(owner.ownership(), Ownership::Free);
}

use common::{cfg, make, payload, ports, setup};
use gcip::{
    kci::{self, Opcode},
    uci,
};
use gcip_mailbox_model::{Faults as QueueFaults, Operation};
use gcip_runtime::{Access, Grant};
use google_gxp::{Boot, Context, Error, Fault, Invalid, Link, Silicon, Work};
use google_gxp_model::fixture::Files;
use hw::{BusAddr, Segment};

#[test]
fn v2_split_configuration_and_preserved_cache_policy() {
    let s = world();
    let mut config = cfg();
    config.silicon = Silicon::Native;
    config.cache = gs_ssmt::Policy::partition(gs_ssmt::Setting::Fixed(6));
    config.routes.pids = 1 << 6;
    let mut owner = make(&s, s.mmio(), &config);
    let mut p = ports(&s);
    let files = Files::new(2);
    let images = files.parse().unwrap();
    let properties = [0x6a; 256];
    let mut boot = Boot::new(&images);
    boot.properties = Some(&properties);
    boot.diagnostics.logs[0] =
        Some(Grant::new(0x90000, 0x4_0000_0000, 4096, Access::ReadWrite).unwrap());
    s.with_device(|m, _| {
        for bank in &mut m.routes {
            assert!(bank.seed(Field::ReadPid, 1, 0x8000_0000));
        }
    });
    s.run(owner.start(&s, &mut p.services(), &boot)).unwrap();
    let client = open(&s, &mut owner, &mut p, 1);
    s.with_device(|m, _| {
        assert_eq!(m.register(regs::LPM_OPS.at(116, 4)), 0);
        assert_eq!(
            m.control
                .commands()
                .iter()
                .find(|e| e.operation == Operation::Control(Opcode::Properties))
                .unwrap()
                .data,
            properties
        );
        for bank in &m.routes {
            assert_eq!(bank.word(Field::ReadPid, 1), Some(6));
        }
    });
    let mapped = |address: u64, write| {
        p.power
            .translate(Domain::Client(1), Segment::new(BusAddr(address), 16), write)
    };
    assert!(mapped(0x10000, true).is_some());
    assert!(mapped(0x20000, true).is_some());
    assert!(mapped(0x30000, false).is_some());
    assert_eq!(mapped(0x30000, true), None);
    assert!(mapped(0x31000, true).is_some());
    assert!(mapped(0x90000, true).is_some());
    assert_eq!(owner.logger(&s, 0).unwrap().available, 0);
    assert!(owner.logger(&s, 1).is_err());
    close(&s, &mut owner, &mut p, client);
    stop(&s, &mut owner, &mut p);
    s.with_device(|m, _| {
        for bank in &m.routes {
            assert_eq!(bank.word(Field::ReadPid, 1), Some(0x8000_0000));
        }
    });
}
#[test]
fn ordinary_clients_do_not_reuse_foreign_memory_or_old_handles() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let a = open(&s, &mut owner, &mut p, 1);
    let candidate = |id| Context {
        id,
        cores: 1,
        scratch: &[],
        payload: &[],
    };
    for id in [0, 1, 4, 128, 255] {
        assert_eq!(
            s.run(owner.open(&s, &mut p.power, candidate(id))),
            Err(Invalid::Client.into())
        );
    }
    let aliases = [payload(1)];
    assert_eq!(
        s.run(owner.open(
            &s,
            &mut p.power,
            Context {
                payload: &aliases,
                ..candidate(2)
            }
        )),
        Err(Invalid::Memory.into())
    );
    let b = open(&s, &mut owner, &mut p, 2);
    assert_ne!(a.slice(), b.slice());
    assert_eq!(
        s.run(owner.open(&s, &mut p.power, candidate(3))),
        Err(Invalid::Capacity.into())
    );
    for (addr, len, cores) in [(0x10000, 4, 1), (0x80000, 8193, 1), (0x80000, 64, 3)] {
        let bad = Work::core(
            Segment::new(BusAddr(addr), len),
            cores,
            uci::Power::default(),
        )
        .unwrap();
        assert_eq!(owner.submit(&s, a, bad), Err(Invalid::Memory.into()));
    }
    close(&s, &mut owner, &mut p, a);
    let next = open(&s, &mut owner, &mut p, 1);
    assert_ne!(a, next);
    assert_eq!(a.slice(), next.slice());
    assert_eq!(owner.submit(&s, a, work()), Err(Invalid::Client.into()));
    assert_eq!(
        s.run(owner.close(&s, &mut p.power, a)),
        Err(Invalid::Client.into())
    );
    close(&s, &mut owner, &mut p, b);
    close(&s, &mut owner, &mut p, next);
    stop(&s, &mut owner, &mut p);
}
#[test]
fn opaque_jobs_wakelocks_and_out_of_order_replies_preserve_credits() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let a = open(&s, &mut owner, &mut p, 1);
    let b = open(&s, &mut owner, &mut p, 2);
    s.with_device(|m, _| {
        m.user.inject(QueueFaults {
            hold: true,
            ..QueueFaults::default()
        });
    });
    let mut first = Work::opaque([0xd1; 48]);
    first.runtime = b"runtime";
    first.timeout_ms = 120;
    let tickets = [
        owner.submit(&s, a, first).unwrap(),
        owner
            .submit(&s, b, Work::wakelock(uci::Power { dsp: 4, memory: 1 }))
            .unwrap(),
        owner.submit(&s, b, work()).unwrap(),
        owner.submit(&s, a, work()).unwrap(),
    ];
    assert_eq!(owner.in_flight(a), 2);
    assert_eq!(owner.submit(&s, a, work()), Err(Invalid::Credit.into()));
    assert_eq!(
        s.run(owner.close(&s, &mut p.power, b)),
        Err(Invalid::Busy.into())
    );
    assert!(matches!(s.run(owner.wait(&s)), Err(Error::Timeout { .. })));
    assert_eq!(owner.state(), State::Running);
    assert_eq!(owner.outstanding(), 4);
    s.with_device(|m, _| {
        let seen = m.user.commands();
        assert_eq!(&seen[0].raw[16..], &[0xd1; 48]);
        let extra = gcip::extra::View::parse(&seen[0].data).unwrap();
        assert_eq!(extra.runtime(), b"runtime");
        assert_eq!(extra.timeout_ms(), 120);
        assert_eq!(seen[1].operation, Operation::Uci(uci::Kind::Null));
    });
    for t in tickets.into_iter().rev() {
        s.with_device(|m, cx| assert!(m.user.release(cx, true)));
        assert_eq!(s.run(owner.wait(&s)).unwrap().ticket, t);
    }
    assert_eq!(owner.outstanding(), 0);
    close(&s, &mut owner, &mut p, b);
    close(&s, &mut owner, &mut p, a);
    stop(&s, &mut owner, &mut p);
}

#[test]
fn thermal_limits_metrics_and_independent_reverse_votes() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let r = |code, argument, value| kci::Response {
        sequence: kci::REVERSE + u64::from(code),
        code,
        argument,
        value,
    };
    s.with_device(|m, cx| {
        m.control.reverse(cx, r(3, u16::MAX, 0x0100_0200));
        m.control.reverse(cx, r(6, 0, 0x0200_0040));
        m.control.reverse(cx, r(4, 5, 0));
    });
    let top = owner.irq_handle(Line::Control);
    assert!(owner.on_irq(&s, top.take_irq().unwrap().unwrap()).unwrap());
    while owner.service(&s, &mut p.power).unwrap() {}
    assert_eq!(p.power.votes().interconnect, 256_000);
    assert_eq!(p.power.votes().memory, 512_000);
    assert_eq!(p.power.votes().coherent, 512_000);
    assert_eq!(owner.take_logs(), 5);
    assert_eq!(owner.take_logs(), 0);
    assert_eq!(
        s.run(owner.frequency(&s, &mut p.power, 500, 400)),
        Err(Invalid::Config.into())
    );
    s.run(owner.frequency(&s, &mut p.power, 100, 400)).unwrap();
    s.run(owner.thermal(&s, &mut p.power, true)).unwrap();
    s.run(owner.throttle(&s, &mut p.power, 2)).unwrap();
    s.run(owner.thermal(&s, &mut p.power, false)).unwrap();
    s.run(owner.rate_floor(&s, &mut p.power, 256_000)).unwrap();
    assert_eq!(p.power.rate(), 256_000);
    let mut buf = [0; kci::USAGE];
    let report = s.run(owner.usage(&s, &mut p.power, &mut buf)).unwrap();
    assert_eq!(report.version(), 2);
    assert_eq!(report.metrics().count(), 1);
    s.with_device(|m, _| {
        assert_eq!(
            m.control
                .commands()
                .iter()
                .filter(|e| e.operation == Operation::Control(Opcode::ReverseAck))
                .count(),
            3
        );
    });
    stop(&s, &mut owner, &mut p);
}
#[test]
fn mcu_log_and_trace_consume_only_published_bytes() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    s.with_device(|m, cx| {
        let log = m.control.mapping(Opcode::Log).unwrap().addr;
        let trace = m.control.mapping(Opcode::Trace).unwrap().addr;
        cx.write(log.offset(128), &[1, 0, 4, 0]);
        cx.write(log.offset(142), b"data");
        cx.write_u32_le(log.offset(64), 18);
        cx.write(trace.offset(128), b"stream");
        cx.write_u32_le(trace.offset(64), 6);
    });
    let mut out = [0; 4];
    assert_eq!(owner.log(&s, &mut out).unwrap().unwrap().length, 4);
    assert_eq!(out, *b"data");
    assert_eq!(owner.trace(&s, &mut out).unwrap(), 4);
    assert_eq!(out, *b"stre");
    assert_eq!(owner.trace(&s, &mut out).unwrap(), 2);
    assert_eq!(&out[..2], b"am");
    stop(&s, &mut owner, &mut p);
}
#[test]
fn refused_allocation_rolls_back_both_stream_banks() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    s.with_device(|m, _| {
        m.control.inject(QueueFaults {
            reject: Some((Opcode::Allocate, 8)),
            ..QueueFaults::default()
        });
    });
    let client = Context {
        id: 1,
        cores: 1,
        scratch: &[],
        payload: &[],
    };
    assert_eq!(
        s.run(owner.open(&s, &mut p.power, client)),
        Err(Error::Device(Fault::Status(8)))
    );
    assert_eq!(owner.state(), State::Running);
    assert_eq!(owner.clients().count(), 0);
    assert!(!p.power.attached(Domain::Client(1)));
    s.with_device(|m, _| {
        for bank in &m.routes {
            assert_eq!(bank.word(Field::ReadVid, 1), Some(0));
        }
    });
    let next = open(&s, &mut owner, &mut p, 1);
    close(&s, &mut owner, &mut p, next);
    stop(&s, &mut owner, &mut p);
}
#[test]
fn offload_teardown_requires_confirmed_unlink() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let client = open(&s, &mut owner, &mut p, 1);
    s.run(owner.link(&s, &mut p.power, client, 9)).unwrap();
    assert_eq!(owner.link_state(client), Ok(Link::Active(9)));
    assert_eq!(
        s.run(owner.stop(&s, &mut p.services())),
        Err(Invalid::Busy.into())
    );
    assert_eq!(
        s.run(owner.close(&s, &mut p.power, client)),
        Err(Invalid::Busy.into())
    );
    s.with_device(|m, _| {
        assert_eq!(m.control.linked(1), Some(9));
        m.control.inject(QueueFaults {
            reject: Some((Opcode::Unlink, 7)),
            ..QueueFaults::default()
        });
    });
    assert_eq!(
        s.run(owner.unlink(&s, &mut p.power, client)),
        Err(Error::Device(Fault::Status(7)))
    );
    assert_eq!(owner.link_state(client), Ok(Link::Active(9)));
    s.run(owner.unlink(&s, &mut p.power, client)).unwrap();
    assert_eq!(owner.link_state(client), Ok(Link::Idle));
    close(&s, &mut owner, &mut p, client);
    stop(&s, &mut owner, &mut p);
}
#[test]
fn one_fatal_client_leaves_other_domains_available() {
    let s = world();
    let (mut owner, mut p) = bring_up(&s);
    let a = open(&s, &mut owner, &mut p, 1);
    let b = open(&s, &mut owner, &mut p, 2);
    s.with_device(|m, cx| {
        m.control.reverse(
            cx,
            kci::Response {
                sequence: kci::REVERSE + 4,
                code: 5,
                argument: 1,
                value: 1,
            },
        );
    });
    assert!(owner.service(&s, &mut p.power).unwrap());
    assert_eq!(owner.submit(&s, a, work()), Err(Invalid::Client.into()));
    let ticket = owner.submit(&s, b, work()).unwrap();
    assert_eq!(s.run(owner.wait(&s)).unwrap().ticket, ticket);
    close(&s, &mut owner, &mut p, a);
    close(&s, &mut owner, &mut p, b);
    assert_eq!(owner.signals().fatal(), 0);
    stop(&s, &mut owner, &mut p);
}
#[test]
fn clean_restart_reauthenticates_the_complete_set() {
    let s = world();
    let (mut owner, mut p) = setup(&s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    for _ in 0..2 {
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images)))
            .unwrap();
        s.run(owner.stop(&s, &mut p.services())).unwrap();
    }
    s.with_device(|m, _| {
        assert_eq!(m.boots(), &[0, 0]);
        assert_eq!(m.gsa.log.iter().filter(|x| x.0 == 240).count(), 8);
    });
    p.end(&s);
}
